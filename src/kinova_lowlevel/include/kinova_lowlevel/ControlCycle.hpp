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
 *   force -> reflex -> twist -> clip -> rotate to base -> DLS -> clip -> integrate
 *
 * Ownership: ControlCycle owns its KinovaKinematics and SafetyFilter by value.
 * The filter is owned rather than borrowed because its InterventionCounter
 * accumulates over the whole run and is the evidence behind the "zero bound
 * violations" claim; a second copy would split that count.
 */

#include "kinova_kinematics/KinovaKinematics.hpp"
#include "kinova_kinematics/SafetyFilter.hpp"

#include <eigen3/Eigen/Dense>
#include <array>
#include <cstddef>

namespace kinova_lowlevel {

inline constexpr std::size_t kNumJoints = 7;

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
};

class ControlCycle {
public:
    /**
     * @param q_init        [rad] seeds the integrator. Commanded-anchor
     *                      integration needs the previous target, so that state
     *                      lives here and is never re-anchored to the measured
     *                      position.
     * @param bounds        Safety limits for all three filter sites.
     * @param lambda        DLS damping, > 0 and finite. Provisional 0.05, to be
     *                      set by the lambda sweep. Lives below the portability
     *                      contract: re-tuned per robot, never seen by the policy.
     * @param tool_offset_z [m] flange-to-tip distance forwarded to the
     *                      kinematics. Default 0.113 m, measured on the current
     *                      test handle.
     */
    ControlCycle(const std::array<double, kNumJoints>& q_init,
                 const SafetyBounds& bounds,
                 double lambda        = 0.05,
                 double tool_offset_z = 0.113);

    /**
     * @brief Run one control cycle.
     *
     * @param q_meas   [rad] measured joint positions. All the joints arrive
     *                 wrapped to (−π, +π]; FK and the Jacobian are built from
     *                 sines and cosines, so no unwrapping is needed here.
     * @param action   The policy action, TASK frame.
     * @param f_n_meas [N] measured contact force along the task-frame contact
     *                 normal, already sign-corrected: positive means pressing
     *                 into the surface, matching Action::f_des. The raw sensor
     *                 reads negative on contact; that flip happens once, at the
     *                 sensor adapter, so this chain has exactly one sign
     *                 convention.
     * @param dt       [s] integration step, one loop period.
     */
    CycleResult step(const std::array<double, kNumJoints>& q_meas,
                     const Action& action,
                     double f_n_meas,
                     double dt);

    /**
     * @brief Set the task frame: the rotation that carries task-frame axes into
     *        base coordinates.
     *
     * The task frame is latched from the end-effector pose at first contact with
     * the socket and held fixed for the rest of the insertion, so the contact
     * normal stays tied to the socket rather than drifting with the tool. The
     * decision of WHEN to latch belongs to the phase logic above this class;
     * ControlCycle only stores what it is given and applies it every cycle.
     *
     * Defaults to identity, which makes the task frame the base frame.
     */
    void setTaskFrame(const Eigen::Matrix3d& R_base_task) {
        R_base_task_ = R_base_task;
    }

    /// Current task frame, as set by setTaskFrame().
    const Eigen::Matrix3d& taskFrame() const { return R_base_task_; }

    /// Cumulative safety interventions over the run.
    const InterventionCounter& interventions() const {
        return filter_.interventions();
    }

    // ControlCycle.hpp, public
   uint8_t lastPosRefusedMask() const { return last_pos_refused_mask_; }

private:
    /**
     * @brief Turn a force error into a velocity along the contact normal.
     *
     * Step 1 holds this at zero: the chain is wired end to end so the measured
     * cycle cost is the real one, and bringing the reflex to life is a change of
     * body rather than a change of shape. Non-const and taking dt because the
     * admittance law it will become carries state across cycles.
     *
     * @return vz [m/s], TASK frame, along the contact normal.
     */
    double admittanceReflex(double f_n_des, double f_n_meas, double dt);

    /// [rad] The integrator state: the joint target actually commanded.
    std::array<double, kNumJoints> q_send_{};

    /// Task-frame axes expressed in base coordinates. Identity until latched.
    Eigen::Matrix3d R_base_task_ = Eigen::Matrix3d::Identity();

    KinovaKinematics kin_;
    SafetyFilter     filter_;
    double           lambda_;

    // ControlCycle.hpp, private
    uint8_t last_pos_refused_mask_ = 0;
    
};

}  // namespace kinova_lowlevel
