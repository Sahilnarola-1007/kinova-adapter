#include "kinova_lowlevel/ControlCycle.hpp"

#include <limits>

namespace kinova_lowlevel {

ControlCycle::ControlCycle(const std::array<double, kNumJoints>& q_init,
                           const SafetyBounds& bounds,
                           double lambda,
                           double tool_offset_z)
    : q_send_(q_init),
      kin_(tool_offset_z),
      filter_(bounds),
      lambda_(lambda) {}

// -----------------------------------------------------------------------------
// Admittance reflex — Step 1 placeholder.
// -----------------------------------------------------------------------------
// Holds at zero so the arm makes no motion along the contact normal. Everything
// around it is already wired, so the measured cycle budget is the real one and
// enabling compliance later changes only what is inside this function.
double ControlCycle::admittanceReflex(double f_n_des, double f_n_meas, double dt) {
    (void)f_n_des;
    (void)f_n_meas;
    (void)dt;
    return 0.0;
}

// -----------------------------------------------------------------------------
// One control cycle.
// -----------------------------------------------------------------------------
// Twelve steps, in this order for reasons worth stating:
//
//   The force limit comes first so the reflex chases a target that is already
//   inside bounds, rather than being corrected after the fact.
//
//   Forward kinematics comes before the Cartesian limit because that limit needs
//   to know where the end-effector is, to test it against the workspace box.
//   One FK evaluation serves both the position and the rotation.
//
//   The Cartesian limit comes before the rotation into the base frame. Rotating
//   first would still respect the workspace box, but the tangential-speed bound
//   would then be applied to base-frame components that no longer mean
//   "tangential" — the limit would be enforced on the wrong quantity.
//
//   The Jacobian is computed once and used twice: for manipulability and for the
//   solve. Asking the kinematics for a joint velocity directly would recompute
//   it internally and discard it, costing a second finite-difference sweep every
//   millisecond for a number already in hand.
//
//   Integration is last and conditional. Everything before it is a pure
//   function of the inputs; this is the only line that changes the object.
//
// Everything runs in radians and metres. The one frame change is step 7.
CycleResult ControlCycle::step(const std::array<double, kNumJoints>& q_meas,
                               const Action& action,
                               double f_n_meas,
                               double dt) {
    
    last_pos_refused_mask_ = 0;
    
    // Start from the hold result. If anything downstream fails we return this
    // unchanged: the previous target, re-sent. The arm stops because its target
    // stops advancing, not because we command it to stop.
    CycleResult out;
    out.q_send = q_send_;
    out.w      = std::numeric_limits<double>::quiet_NaN();
    out.ik_ok  = false;

    // 1 — Limit the commanded force.
    const ForceFilterResult force = filter_.clipForce(action.f_des);

    // 2 — Force becomes velocity along the contact normal.
    const double vz = admittanceReflex(force.value, f_n_meas, dt);

    // 3 — Assemble the full task-frame twist. This is the one place the five
    //     policy channels and the reflex channel meet.
    Eigen::Matrix<double, 6, 1> twist_task;
    twist_task << action.vx, action.vy, vz,      // linear  [m/s]
                  action.wx, action.wy, action.wz;  // angular [rad/s]

    // 4 — Where the tool actually is.
    const Eigen::Matrix4d T_base_tool = kin_.computeFK(q_meas);

    // 5 — Position feeds the workspace test inside the next step.
    const Eigen::Vector3d p_base = kin_.getPosition(T_base_tool);

    // 6 — Limit the twist while it is still expressed in task axes, where the
    //     bounds were defined. Motion along the contact normal is deliberately
    //     left out of these norms: that axis is already limited by step 1, and
    //     two limiters in series on one axis work against each other.
    const CartesianFilterResult cart = filter_.clipCartesian(twist_task, p_base);

    // 7 — Task frame to base frame. Both halves rotate by the same matrix:
    //     angular velocity is a vector and transforms like one. Rotating only
    //     the linear half is a silent failure — the arm would travel correctly
    //     and turn wrongly, with nothing reported.
    Eigen::Matrix<double, 6, 1> twist_base;
    twist_base.head<3>() = R_base_task_ * cart.twist.head<3>();
    twist_base.tail<3>() = R_base_task_ * cart.twist.tail<3>();

    // 8 — Jacobian at the measured configuration, not the commanded one. The
    //     servo lags the command, and once there is contact the arm is pushed
    //     off its reference, so the commanded pose describes an arm that is not
    //     there.
    const Eigen::Matrix<double, 6, 7> J = kin_.computeJacobian(q_meas);

    // 9 — Singularity monitor. Reported every cycle whether or not the solve
    //     succeeds, so a run that fails still shows how close to singular it was.
    out.w = kin_.manipulability(J);

    // 10 — Damped least squares: the joint velocities that best produce the
    //      requested twist, damped so that approaching a singularity costs
    //      accuracy instead of producing enormous joint speeds.
    const DlsResult dls = kin_.solveDLS(J, twist_base, lambda_);
    if (!dls.ok) {
        return out;   // hold: integrator untouched, previous target re-sent
    }

    // 11 — Limit joint velocity. The whole seven-vector scales by one factor;
    //      clipping joints individually would bend the Cartesian direction of
    //      the motion, while scaling only slows it down along the same path.
    const Eigen::Matrix<double, kNumJoints, 1> q_send_eig(q_send_.data());
    const JointFilterResult joint = filter_.clipJoint(dls.qdot, q_send_eig);

    last_pos_refused_mask_ = joint.pos_refused_mask;
    // 12 — Advance the target from the PREVIOUS TARGET, never from the measured
    //      position. Re-anchoring on the measurement each cycle pins the
    //      command-to-actual gap to a single step and the arm reaches only a
    //      fraction of the requested speed.
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        q_send_[i] += joint.qdot[static_cast<int>(i)] * dt;
    }

    out.q_send = q_send_;
    out.ik_ok  = true;
    return out;
}

}  // namespace kinova_lowlevel
