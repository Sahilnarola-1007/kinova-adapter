#pragma once

/**
 * @file GravityCompensator.hpp
 * @brief Removes the tool's own weight, and a constant sensor offset, from the
 *        measured wrench before it reaches ControlCycle::step().
 *
 * ── GravityCompensator ───────────────────────────────────────────────────────
 * Layer:   Below the contract (adapter), 1 kHz path; called by the runner BEFORE
 *          ControlCycle::step(), which is unchanged and takes the result as f_tool
 * Side:    OBS only. Nothing on the action side reads or writes it.
 * In:      raw wrench [F; tau] ON the tool, TOOL frame of computeFK, raw sign;
 *          R_base_tool from computeFK(q_meas) of the same cycle, or q_meas [rad]
 * Out:     [F; tau] with the tool's weight and the tare bias removed, TOOL frame
 * Frames:  gravity is (0, 0, -g) in BASE; the CoG and every torque are about the
 *          sensor's tool-side face (ft_site in the simulation), in TOOL axes
 * Units:   N, N*m, kg, m, m/s^2, rad
 * Fails:   bad constructor parameter -> std::invalid_argument; non-finite input,
 *          empty tare or compensate before tare -> false, state and output unchanged
 * ─────────────────────────────────────────────────────────────────────────────
 *
 * The model, in the TOOL frame:
 *   F_g   = R_base_tool^T * (0, 0, -m*g)
 *   tau_g = c x F_g
 *   tare:       bias = mean(raw samples) - [F_g; tau_g]   at the tare pose
 *   every cycle: out = raw - [F_g; tau_g] - bias
 *
 * Why a model and not a re-tare: a one-off tare is right only at the pose it
 * was taken. Reorienting the tool by theta moves its weight by up to
 * m*g*2*sin(theta/2) between axes, most of it onto the force-controlled axis.
 * The bias then holds whatever the model cannot explain at the tare pose, for
 * example a sensor zero taken at a different pose.
 *
 * Why R from computeFK and not the arm's reported orientation: it is the same
 * rotation ControlCycle projects the force with, so the compensation and the
 * projection cannot disagree about where the tool points.
 *
 * Deliberately absent: no filter, no dead zone, no fallback force source. The
 * output is the raw reading minus a model; anything that changes its dynamics
 * belongs to the caller, and is visible there.
 */

#include "kinova_kinematics/KinovaKinematics.hpp"
#include "kinova_lowlevel/ControlCycle.hpp"

#include <eigen3/Eigen/Dense>
#include <array>
#include <vector>

namespace kinova_lowlevel {

/// [F; tau]: force [N] then torque [N*m], TOOL frame.
using Wrench6 = Eigen::Matrix<double, 6, 1>;

class GravityCompensator {
public:
    /**
     * @param mass_kg     tool mass distal to the sensor's measuring plane [kg], >= 0
     * @param cog_tool_m  tool centre of gravity [m], TOOL frame, measured from the
     *                    sensor's tool-side face
     * @param g           gravitational acceleration [m/s^2], > 0
     * @throws std::invalid_argument on mass < 0, g <= 0, or any non-finite value
     */
    GravityCompensator(double mass_kg, const Eigen::Vector3d& cog_tool_m,
                       double g = 9.81);

    /// The tool's weight as the sensor sees it at R_base_tool: [F_g; tau_g], TOOL frame.
    Wrench6 gravityWrench(const Eigen::Matrix3d& R_base_tool) const;

    /// Store bias = mean(raw) - gravityWrench(R). False, bias unchanged, if raw is
    /// empty or any sample or R is non-finite.
    bool tare(const std::vector<Wrench6>& raw, const Eigen::Matrix3d& R_base_tool);

    /// out = raw - gravityWrench(R) - bias. False, out unchanged, before the first
    /// successful tare or if raw or R is non-finite.
    bool compensate(const Wrench6& raw, const Eigen::Matrix3d& R_base_tool,
                    Wrench6& out) const;

    /// tare() at the rotation computeFK(q_meas) reports. q_meas [rad], any wrap.
    bool tareAt(const std::vector<Wrench6>& raw,
                const std::array<double, kNumJoints>& q_meas);

    /// compensate() at the rotation computeFK(q_meas) reports. q_meas [rad], any wrap.
    bool compensateAt(const Wrench6& raw, const std::array<double, kNumJoints>& q_meas,
                      Wrench6& out) const;

    /// Last stored bias [F; tau], TOOL frame; zero before the first tare.
    const Wrench6& bias() const { return bias_; }
    bool tared() const { return tared_; }
    double mass() const { return m_; }    ///< [kg]
    double g() const { return g_; }       ///< [m/s^2]

private:
    Eigen::Matrix3d rotationAt(const std::array<double, kNumJoints>& q_meas) const;

    // Only the rotation of computeFK is used, and the tool offset lies along tool
    // z, so the default offset gives the same R as any other.
    KinovaKinematics kin_;
    double           m_;
    double           g_;
    Eigen::Vector3d  c_;
    Wrench6          bias_ = Wrench6::Zero();
    bool             tared_ = false;
};

}  // namespace kinova_lowlevel
