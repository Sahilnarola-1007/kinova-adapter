#pragma once

/**
 * @file ControlCycle.hpp
 * @brief The per-cycle control chain for the 1 kHz low-level loop.
 *
 * Takes one policy action and one joint measurement, returns the next commanded
 * joint position. Radians in, radians out. Knows nothing about Kortex,
 * transports, timing, threads or files — the single rad->deg conversion and all
 * I/O live in step1_loop.
 *
 * This class MEASURES; it never DECIDES. It reports `ik_ok` and `w` as plain
 * numbers and leaves the thresholds and the abort to the caller. Thresholds are
 * tuning and change often; the chain is math and should not need retesting when
 * a threshold moves.
 *
 * The chain in one line:
 *   FK -> project force -> reflex -> twist -> speed limits (task) -> rotate to
 *      base -> workspace box (base) -> DLS -> joint limits -> integrate
 *
 * Ownership: ControlCycle owns its KinovaKinematics and SafetyFilter by value.
 * The filter is owned rather than borrowed because its InterventionCounter
 * accumulates over the whole run and is the evidence behind the "zero bound
 * violations" claim; a second copy would split that count.
 */

#include "kinova_kinematics/KinovaKinematics.hpp"
#include "kinova_kinematics/SafetyFilter.hpp"
#include "admittance_controller/force_controller_pi.hpp"

#include <eigen3/Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace kinova_lowlevel {

inline constexpr std::size_t kNumJoints = 7;

/// ControlCycle's default DLS damping and flange-to-tip distance [m], named so
/// every caller, including the Python binding, reads the one value.
inline constexpr double kDefaultLambda      = 0.01;
inline constexpr double kDefaultToolOffsetZ = 0.113;   // [m]

/**
 * @brief One policy action, expressed in the TASK frame.
 *
 * Five velocity channels, not six. There is no vz: motion along the contact
 * normal is produced by the admittance reflex from the force channel. Because
 * the struct has no vz field, force and velocity can never be commanded on the
 * same axis — the rule is enforced by the type, not by a runtime check.
 *
 * The orientation channels are angular velocity, not a rotation representation.
 * Nothing here needs normalising or orthogonalising.
 */
struct Action {
    double f_des = 0.0;   ///< [N]     desired force along the contact normal
    double vx    = 0.0;   ///< [m/s]
    double vy    = 0.0;   ///< [m/s]
    double wx    = 0.0;   ///< [rad/s]
    double wy    = 0.0;   ///< [rad/s]
    double wz    = 0.0;   ///< [rad/s]
};

/**
 * @brief What one cycle produces.
 *
 * `w` and `ik_ok` describe two different failures and the caller branches on
 * both:
 *   w ~ 0    the arm is genuinely near a singularity — a real configuration
 *   w = NaN  the Jacobian was non-finite, so w could not be computed at all
 *   ik_ok    false means the DLS solve produced nothing usable; `q_send` is then
 *            the PREVIOUS target, unchanged, so re-sending it holds the arm.
 */
struct CycleResult {
    std::array<double, kNumJoints> q_send{};   ///< [rad] commanded joint positions
    double w     = 0.0;                        ///< manipulability; NaN if J non-finite
    bool   ik_ok = false;
    double vz    = 0.0;                        ///< [m/s] task-z velocity chosen by the switch, before the safety filter
    bool   in_contact = false;                 ///< contact state after this cycle's force sample
    double f_n   = std::numeric_limits<double>::quiet_NaN();
                                               ///< [N] measured force along the task-frame contact normal,
                                               ///< positive = pressing. NaN if the force sample was non-finite.
};

class ControlCycle {
public:
    /**
     * @param q_init        [rad] seeds the integrator. Commanded-anchor
     *                      integration needs the previous target, so that state
     *                      lives here and is never re-anchored to the measured
     *                      position.
     * @param bounds        Safety limits for all three filter sites.
     * @param lambda        DLS damping, > 0 and finite. Default 0.01: at 0.05 the
     *                      damping turned a pure task-z command into 1.5 % lateral
     *                      motion at the tool-down pose, a leak the policy must not
     *                      have to learn. Lives below the portability contract:
     *                      re-tuned per robot, never seen by the policy.
     * @param tool_offset_z [m] flange-to-tip distance forwarded to the
     *                      kinematics. Default 0.113 m, measured on the current
     *                      test handle.
     */
    ControlCycle(const std::array<double, kNumJoints>& q_init,
                 const SafetyBounds& bounds,
                 double lambda        = kDefaultLambda,
                 double tool_offset_z = kDefaultToolOffsetZ);

    /**
     * @brief Run one control cycle.
     *
     * @param q_meas   [rad] measured joint positions. All the joints arrive
     *                 wrapped to (−π, +π]; FK and the Jacobian are built from
     *                 sines and cosines, so no unwrapping is needed here.
     * @param action   The policy action, TASK frame.
     * @param f_tool   [N] measured force, raw sensor sign, expressed in the
     *                 tool frame of computeFK: the force the environment exerts
     *                 ON the tool. Pressing the tool toward the flange reads
     *                 negative z (verified 16 Oct 2026). Tare is the caller's
     *                 responsibility; no offset is removed here.
     *
     *                 step() turns this into the scalar the reflex uses:
     *                     f_n = -(R_base_tool^T * z_task) . f_tool
     *                 where z_task is task +z in base axes, so
     *                 R_base_tool^T * z_task is the press direction in tool
     *                 axes. The minus sign is the ONLY sign flip on the force
     *                 path, and it lives here, next to the projection it
     *                 belongs to. Task +z points into the surface and the
     *                 surface pushes back along -z_task, so f_n > 0 means
     *                 pressing, matching Action::f_des.
     *
     *                 Any non-finite component makes f_n non-finite: vz is held
     *                 at zero and the contact state is left as it was.
     * @param dt       [s] integration step, one loop period.
     */
    CycleResult step(const std::array<double, kNumJoints>& q_meas,
                     const Action& action,
                     const Eigen::Vector3d& f_tool,
                     double dt);

    /**
     * @brief Set the task frame: the rotation that carries task-frame axes into
     *        base coordinates. Task +z is the press direction, into the surface.
     *
     * The frame describes the TARGET, not the tool: it comes from the target's
     * pose (a taught surface or socket pose now, a perception estimate later)
     * and is frozen once contact starts, so the contact normal stays tied to the
     * target rather than drifting with the tool. Which frame to use, and when to
     * set it, belongs to the layer above this class; ControlCycle only stores
     * what it is given and applies it every cycle. A frame that is not a proper
     * rotation is the caller's error and is not checked here.
     *
     * Defaults to identity, which makes the task frame the base frame.
     */
    void setTaskFrame(const Eigen::Matrix3d& R_base_task) {
        R_base_task_ = R_base_task;
    }

    /**
     * @brief Measured force along task +z at configuration q, positive = pressing.
     *
     * The same projection step() applies (one implementation, one sign flip),
     * offered separately so a caller can check the reading before the loop
     * starts — for example, that a freshly tared sensor reads near zero in
     * free space. Not for the 1 kHz path: it runs its own FK.
     *
     * @param q      [rad] joint configuration.
     * @param f_tool [N] raw sensor reading, tool frame of computeFK.
     * @return f_n [N]; non-finite if any input is non-finite.
     */
    double measuredNormalForce(const std::array<double, kNumJoints>& q,
                               const Eigen::Vector3d& f_tool) const;

    /// Current task frame, as set by setTaskFrame().
    const Eigen::Matrix3d& taskFrame() const { return R_base_task_; }

    /// Cumulative safety interventions over the run.
    const InterventionCounter& interventions() const {
        return filter_.interventions();
    }

    /// Joints Site 3 position-refused in the last step(); bit j = joint j.
    uint8_t lastPosRefusedMask() const { return last_pos_refused_mask_; }

    /// Reflex gains. kp [m/s per N], ki [m/s per N.s].
    void setReflexGains(double kp, double ki) {
        force_pi_ = admittance::ForceControllerPI(kp, ki, 0.001, kReflexVzMax);
    }

    /// True while the measured force says the tool is touching the surface.
    bool inContact() const { return in_contact_; }

    void setApproachSpeed(double v) { approach_vz_ = v; }

private:
    /**
     * @brief Turn a force error into a velocity along the contact normal.
     *
     * A PI law on (f_n_des - f_n_meas). Non-const and taking dt because the
     * integral term carries state across cycles.
     *
     * @return vz [m/s], TASK frame, along the contact normal.
     */
    double admittanceReflex(double f_n_des, double f_n_meas, double dt);

    /**
     * @brief f_n = -(R_base_tool^T * z_task) . f_tool — the only sign flip on the
     *        force path. See step() for the derivation.
     */
    double projectNormal(const Eigen::Matrix3d& R_base_tool,
                         const Eigen::Vector3d& f_tool) const;

    /// [rad] The integrator state: the joint target actually commanded.
    std::array<double, kNumJoints> q_send_{};

    /// Task-frame axes expressed in base coordinates. Identity until latched.
    Eigen::Matrix3d R_base_task_ = Eigen::Matrix3d::Identity();

    KinovaKinematics kin_;
    SafetyFilter     filter_;
    double           lambda_;

    // Kept between calls so the caller can log which joints were refused. A
    // refusal does not fail the cycle, so it is not visible in CycleResult's
    // ik_ok; without this the joint simply stops and nothing records why.
    uint8_t last_pos_refused_mask_ = 0;
    
    // Contact switch with two thresholds: on at f_on_, off at the lower f_off_.
    double f_on_  = 1.0;   // [N]
    double f_off_ = 0.5;   // [N]
    bool   in_contact_ = false;

    // Approach speed along task +z (into the surface) while not in contact.
    double approach_vz_ = 0.002;   // [m/s]

    // Reflex: the PI from the admittance controller. kp = 0.0003 m/s per N,
    // ki = 0, output limit 0.02 m/s. Its constructor dt is not used here:
    // step() passes the real dt on every call.
    static constexpr double kReflexVzMax = 0.02;   // [m/s]
    admittance::ForceControllerPI force_pi_{0.0003, 0.0, 0.001, kReflexVzMax};
};

}  // namespace kinova_lowlevel
