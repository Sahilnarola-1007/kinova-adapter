/**
 * @file SensorToTool.hpp
 * @brief Raw MuJoCo ft_site reading -> the tool-frame wrench convention.
 *
 * ── sensorToTool ─────────────────────────────────────────────────────────────
 * Layer:   Below the contract (adapter), sim side only
 * Side:    OBS (the force path into ControlCycle::step)
 * In:      f_raw, t_raw — mjData::sensordata for <force>/<torque> on site ft_site,
 *          expressed in that site's own axes [N, N·m]
 * Out:     force/torque ON the tool, in the computeFK TOOL frame, raw sign
 *          (pressing -> NEGATIVE force.z), i.e. exactly what
 *          ControlCycle::step() documents as its f_tool argument
 * ─────────────────────────────────────────────────────────────────────────────
 *
 *     f_tool = -Rz(-90 deg) * F_site        t_tool = -Rz(-90 deg) * T_site
 *
 * The MAE sensor is mounted rotated -90 deg about z relative to the tool frame
 * (Kinova interface module frame): sensor +x = tool -y, sensor +y = tool +x. Site
 * ft_site is declared in those sensor axes, so f_raw is the sim's stand-in for the
 * raw hardware packet and this function performs the same sensor -> tool rotation
 * the hardware driver performs. Declaring ft_site in tool axes instead would make
 * the rotation an identity that nothing exercises.
 *
 * The minus sign converts MuJoCo's reading — the force the parent body exerts on the
 * tool — to the external force acting on the tool. Measured: tared reading +26.63951 N
 * along site z while the summed contact normal into the tool was 26.63951 N. It is NOT
 * the sign flip on the force path: that one stays f_n = -(R_base_tool^T . z_task).f_tool
 * inside ControlCycle, which this function feeds a correctly-signed f_tool exactly as
 * the hardware driver does.
 *
 * The two factors are kept visibly separate because a change to one must not look
 * like a change to the other.
 */

#pragma once

#include <eigen3/Eigen/Dense>

namespace kinova_sim
{

/// Force and torque ON the tool, computeFK tool frame, raw sign.
struct ToolWrench
{
    Eigen::Vector3d force  = Eigen::Vector3d::Zero();   ///< [N]
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();   ///< [N·m]
};

/// Rz(−90°) acting on a 3-vector: (vx, vy, vz) -> (vy, -vx, vz). Written out rather
/// than built as a matrix so it reads as the same substitution the driver performs.
inline Eigen::Vector3d rotZneg90(const Eigen::Vector3d& v)
{
    return Eigen::Vector3d(v.y(), -v.x(), v.z());
}

/// Convert one raw ft_site reading to the tool-frame wrench ON the tool.
inline ToolWrench sensorToTool(const Eigen::Vector3d& f_raw,
                               const Eigen::Vector3d& t_raw)
{
    ToolWrench out;
    out.force  = -rotZneg90(f_raw);
    out.torque = -rotZneg90(t_raw);
    return out;
}

}  // namespace kinova_sim
