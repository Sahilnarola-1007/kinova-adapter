#include "kinova_lowlevel/GravityCompensator.hpp"

#include <cmath>
#include <stdexcept>

namespace kinova_lowlevel {

GravityCompensator::GravityCompensator(double mass_kg, const Eigen::Vector3d& cog_tool_m,
                                       double g)
    : m_(mass_kg), g_(g), c_(cog_tool_m) {
    // A zero mass is allowed: the compensator then only removes the tare bias.
    if (!std::isfinite(mass_kg) || mass_kg < 0.0) {
        throw std::invalid_argument("GravityCompensator: mass must be finite and >= 0");
    }
    if (!cog_tool_m.allFinite()) {
        throw std::invalid_argument("GravityCompensator: CoG must be finite");
    }
    // g <= 0 would turn the weight upward, or off, and every compensated reading
    // with it.
    if (!std::isfinite(g) || g <= 0.0) {
        throw std::invalid_argument("GravityCompensator: g must be finite and > 0");
    }
}

Wrench6 GravityCompensator::gravityWrench(const Eigen::Matrix3d& R_base_tool) const {
    // Weight in BASE, expressed in TOOL axes by R^T; its moment about the sensor
    // face is c x F because the weight acts at the CoG.
    const Eigen::Vector3d F = R_base_tool.transpose() * Eigen::Vector3d(0.0, 0.0, -m_ * g_);
    Wrench6 w;
    w.head<3>() = F;
    w.tail<3>() = c_.cross(F);
    return w;
}

bool GravityCompensator::tare(const std::vector<Wrench6>& raw,
                              const Eigen::Matrix3d& R_base_tool) {
    if (raw.empty() || !R_base_tool.allFinite()) return false;
    Wrench6 sum = Wrench6::Zero();
    for (const Wrench6& s : raw) {
        if (!s.allFinite()) return false;
        sum += s;
    }
    bias_ = sum / static_cast<double>(raw.size()) - gravityWrench(R_base_tool);
    tared_ = true;
    return true;
}

bool GravityCompensator::compensate(const Wrench6& raw, const Eigen::Matrix3d& R_base_tool,
                                    Wrench6& out) const {
    if (!tared_ || !raw.allFinite() || !R_base_tool.allFinite()) return false;
    out = raw - gravityWrench(R_base_tool) - bias_;
    return true;
}

bool GravityCompensator::tareAt(const std::vector<Wrench6>& raw,
                                const std::array<double, kNumJoints>& q_meas) {
    return tare(raw, rotationAt(q_meas));
}

bool GravityCompensator::compensateAt(const Wrench6& raw,
                                      const std::array<double, kNumJoints>& q_meas,
                                      Wrench6& out) const {
    return compensate(raw, rotationAt(q_meas), out);
}

Eigen::Matrix3d GravityCompensator::rotationAt(
        const std::array<double, kNumJoints>& q_meas) const {
    // A non-finite q gives a non-finite R, which the R versions refuse.
    return kin_.computeFK(q_meas).topLeftCorner<3, 3>();
}

}  // namespace kinova_lowlevel
