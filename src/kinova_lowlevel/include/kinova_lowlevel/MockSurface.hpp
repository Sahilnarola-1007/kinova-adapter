#pragma once

/**
 * @file MockSurface.hpp
 * @brief A flat, one-sided spring surface and the start pose for the flat-surface test.
 *
 * Test harness only. It gives the 1 kHz chain a contact force to react to when
 * no arm and no sensor are attached. Details: tests/test_contact_mock.md.
 */

#include "kinova_kinematics/KinovaKinematics.hpp"

#include <eigen3/Eigen/Dense>
#include <array>
#include <cstddef>

namespace kinova_lowlevel {

/// Start pose for the flat-surface test, signed degrees: tool pointing straight down.
inline constexpr std::array<double, 7> kToolDownStartPoseDeg = {
    0.0, 30.0, 180.0, -90.0, 0.0, -60.0, 90.0};

/// The same pose in radians.
inline std::array<double, 7> toolDownStartPoseRad() {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    std::array<double, 7> q{};
    for (std::size_t i = 0; i < q.size(); ++i) {
        q[i] = kToolDownStartPoseDeg[i] * kDegToRad;
    }
    return q;
}

/**
 * @brief Horizontal surface at a fixed height that pushes back like a spring.
 *
 * Force = stiffness x depth while the tool tip is below the surface, and exactly
 * zero while it is above. It never pulls. The surface is frictionless: it pushes
 * along base +z only.
 *
 * Two views of the same force:
 *   force()      scalar magnitude [N], positive when pressing. For logging and
 *                for asserting on what the surface actually did.
 *   forceTool()  what a wrist sensor would report [N], in the tool frame of
 *                computeFK, raw sensor sign. This is what ControlCycle::step()
 *                takes.
 */
class MockSurface {
public:
    /**
     * @param surface_z     [m] height of the surface in the BASE frame.
     * @param stiffness     [N/m] force per metre of depth.
     * @param tool_offset_z [m] flange-to-tip distance, same value the loop uses.
     */
    MockSurface(double surface_z, double stiffness, double tool_offset_z = 0.113)
        : kin_(tool_offset_z), surface_z_(surface_z), stiffness_(stiffness) {}

    /// [m] How far the tool tip is below the surface. Negative while above it.
    double depth(const std::array<double, 7>& q_true_rad) const {
        return surface_z_ - kin_.getPosition(kin_.computeFK(q_true_rad)).z();
    }

    /// [N] Normal force magnitude for the arm at q_true. Zero above the surface.
    double force(const std::array<double, 7>& q_true_rad) const {
        const double d = depth(q_true_rad);
        return (d > 0.0) ? stiffness_ * d : 0.0;
    }

    /**
     * @brief [N] The sensor reading for the arm at q_true, tool frame.
     *
     * The surface pushes the tool along base +z: (0, 0, F) in base axes. A
     * sensor bolted to the tool reports that vector in its own axes, so it is
     * rotated by the TRUE tool orientation. With the tool pointing down this
     * gives negative tool z, matching the sign verified on 16 Oct 2026.
     */
    Eigen::Vector3d forceTool(const std::array<double, 7>& q_true_rad) const {
        const Eigen::Matrix4d T = kin_.computeFK(q_true_rad);
        const double d = surface_z_ - kin_.getPosition(T).z();
        const double f = (d > 0.0) ? stiffness_ * d : 0.0;
        return kin_.getRotation(T).transpose() * Eigen::Vector3d(0.0, 0.0, f);
    }

    double surfaceZ() const { return surface_z_; }
    double stiffness() const { return stiffness_; }

private:
    KinovaKinematics kin_;
    double           surface_z_;
    double           stiffness_;
};

}  // namespace kinova_lowlevel
