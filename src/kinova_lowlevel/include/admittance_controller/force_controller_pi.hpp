#ifndef ADMITTANCE_CONTROLLER_FORCE_CONTROLLER_PI_HPP
#define ADMITTANCE_CONTROLLER_FORCE_CONTROLLER_PI_HPP

#include <algorithm>   // std::clamp

namespace admittance {

// ============================================================
// ForceControllerPI — single-axis PI force regulator.
//
// SIGN CONVENTION (task normal):
//   The PI acts on f_n, the measured force projected on the TASK normal
//   (ControlCycle::projectNormal). The force it is projected from is the
//   gravity-compensated tool-frame force step1_loop passes to
//   ControlCycle::step() (GravityCompensator output, raw sign):
//     Pressing along the task normal  →  component along task +z NEGATIVE
//
//   ControlCycle::admittanceReflex (kinova_lowlevel) calls:
//     vz = -force_pi_.update(f_n_des, f_n_meas, dt)
//   with f_n_meas = −(R_base_toolᵀ·z_task)·f_tool from
//   ControlCycle::projectNormal.
//
//   That negation flips the sign so the PI sees:
//     F_desired  > 0   : desired contact force magnitude (e.g. +5 N)
//     F_measured > 0   : contact force after sign flip (-(-5) = +5)
//     e = F_des - F_meas > 0  →  need MORE force
//     v_unsat = -(kp·e + ki·∫e)  →  negative = press harder; the
//     caller's negation turns it into task +z, the press direction
//
//   Anti-windup: conditional integration freezes the integral when
//   the output is saturated AND the error would make it worse.
//   This prevents the -10 N overshoot spike seen at wipe direction
//   reversals with aggressive Ki.
//
// Gains are set by the caller, not here. ControlCycle's default is the
// initializer of its force_pi_ member; ControlCycle::setReflexGains()
// replaces it. step1_loop uses the default and has no gain option;
// kinova_py/scripts/run_surface.py overrides it with --kp/--ki.
// ============================================================
class ForceControllerPI {
public:
  ForceControllerPI(double kp, double ki, double dt, double v_max)
    : kp_(kp),ki_(ki),dt_(dt),v_max_(v_max){}

  // One control step. Returns saturated velocity command [m/s].
    double update(double force_desired, double force_measured) {
        return update(force_desired, force_measured, dt_);
    }

  // Same step with the real elapsed time passed in, for loops whose period is
  // not the fixed dt given to the constructor.
    double update(double force_desired, double force_measured, double dt) {
        double e       = force_desired - force_measured;
        double i_cand  = integral_ + e * dt;
        double v_unsat = -(kp_ * e + ki_ * i_cand);
        double v_sat   = std::clamp(v_unsat, -v_max_, +v_max_);

        bool saturated = (v_unsat != v_sat);
        if (!saturated || sameSign(e, v_sat)) {
            integral_ = i_cand;   // Add integral terms when needed
        }
        return v_sat;
    }

  // Bumpless transfer: call on entering WIPE.
  void reset(double integral_init = 0.0) {
      integral_ = integral_init;
  }

private:
  // helper for the anti-windup guard
  static bool sameSign(double a, double b) {
     return (a >= 0.0) == (b >= 0.0);
  }

  double kp_, ki_, dt_, v_max_;
  double integral_ = 0.0;
};

}  // namespace admittance

#endif