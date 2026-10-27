#include "kinova_lowlevel/ControlCycle.hpp"

#include <algorithm>
#include <cmath>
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
// Admittance reflex.
// -----------------------------------------------------------------------------
double ControlCycle::admittanceReflex(double f_n_des, double f_n_meas, double dt) {
    // ForceControllerPI returns -(kp*e + ki*I): negative means "press". Task +z
    // points into the surface here, so the sign is flipped once, on this line.
    return -force_pi_.update(f_n_des, f_n_meas, dt);
}

// -----------------------------------------------------------------------------
// Measured force along the task normal.
// -----------------------------------------------------------------------------
double ControlCycle::projectNormal(const Eigen::Matrix3d& R_base_tool,
                                   const Eigen::Vector3d& f_tool) const {
    // z_task is the press direction (task +z) in base axes. Rotating it by
    // R_base_tool^T expresses it in tool axes, the axes the sensor reports in,
    // and the dot product keeps only the force along that direction. The
    // surface pushes the tool along -z_task, so the minus sign makes pressing
    // positive. A NaN or inf component propagates into the result.
    const Eigen::Vector3d z_task_tool = R_base_tool.transpose() * R_base_task_.col(2);
    return -z_task_tool.dot(f_tool);
}

double ControlCycle::measuredNormalForce(const std::array<double, kNumJoints>& q,
                                         const Eigen::Vector3d& f_tool) const {
    return projectNormal(kin_.getRotation(kin_.computeFK(q)), f_tool);
}

// -----------------------------------------------------------------------------
// One control cycle.
// -----------------------------------------------------------------------------
// Fourteen steps, in this order for reasons worth stating:
//
//   The force limit comes first so the reflex chases a target that is already
//   inside bounds, rather than being corrected after the fact.
//
//   Forward kinematics comes second, ahead of the contact switch. The measured
//   force arrives in tool axes and the switch needs it along the task normal,
//   so the tool's rotation must be known before the switch runs. FK depends
//   only on q_meas, which nothing in this function changes, so evaluating it
//   earlier changes no result. One FK evaluation serves both the force
//   projection and the workspace test.
//
//   Site 2 is split around the task -> base rotation, so each limit runs in the
//   frame where it is defined (split 24 Oct 2026):
//     - Speed limits (2a) BEFORE the rotation, in the TASK frame. "Tangential"
//       means perpendicular to the contact normal, which is task x and y for any
//       tilt. Limiting base x and y instead let a tilted tool exceed v_tan_max
//       and cut the reflex vz along the insertion axis (30 deg case: 0.171 m/s
//       tangential, vz 0.020 -> 0.003 m/s [COMPUTED 23 Oct 2026]).
//     - Workspace box (2b) AFTER the rotation, in the BASE frame. It compares
//       velocity with a base-frame position, so both must be in base axes. Fed
//       task components with task z pointing down, the box would read an
//       approach toward the floor as motion upward and let it through.
//
//   The Jacobian is computed once and used twice: for manipulability and for the
//   solve. Asking the kinematics for a joint velocity directly would recompute
//   it internally and discard it, costing a second finite-difference sweep every
//   millisecond for a number already in hand.
//
//   Integration is last and conditional. Everything before it is a pure
//   function of the inputs; this is the only line that changes the object.
//
// Everything runs in radians, metres and newtons. There are two frame changes:
// the press direction, base -> tool axes in step 3 (so it can meet the sensor
// reading), and the twist, task -> base in step 8.
CycleResult ControlCycle::step(const std::array<double, kNumJoints>& q_meas,
                               const Action& action,
                               const Eigen::Vector3d& f_tool,
                               double dt) {
    
    last_pos_refused_mask_ = 0;
    
    // Start from the hold result. If anything downstream fails we return this
    // unchanged: the previous target, re-sent. The arm stops because its target
    // stops advancing, not because we command it to stop.
    CycleResult out;
    out.q_send = q_send_;
    out.w      = std::numeric_limits<double>::quiet_NaN();
    out.ik_ok  = false;

    double vz = 0.0;
    // 1 — Limit the commanded force.
    const ForceFilterResult force = filter_.clipForce(action.f_des);

    // 2 — Where the tool actually is.
    const Eigen::Matrix4d T_base_tool = kin_.computeFK(q_meas);
    const Eigen::Matrix3d R_base_tool = T_base_tool.topLeftCorner<3, 3>();

    // 3 — Measured force onto the task normal:
    //     f_n = -(R_base_tool^T * z_task) . f_tool   (projectNormal)
    //     Positive means pressing. This is the only sign flip on the force
    //     path. A NaN or inf component propagates into f_n_meas and is caught
    //     by the isfinite test below.
    const double f_n_meas = projectNormal(R_base_tool, f_tool);
    out.f_n = f_n_meas;

    // 4 — Switch to choose the source of vz.
    //     A negative force cannot be produced against a one-sided surface, so
    //     it is treated as zero. clipForce already turns a non-finite f_des into 0.
    const double f_des = std::max(force.value, 0.0);
    if (std::isfinite(f_n_meas)) {
        // Contact: on at f_on_, off below f_off_, unchanged in between.
        if (f_n_meas >= f_on_) {
            in_contact_ = true;
        } else if (f_n_meas < f_off_) {
            in_contact_ = false;
        }

        if (in_contact_) {
            // Regulates the force. With f_des = 0 it backs off until contact is lost.
            vz = admittanceReflex(f_des, f_n_meas, dt);
        } else {
            force_pi_.reset();
            vz = (f_des > 0.0) ? approach_vz_ : 0.0;
        }
    }
    // A non-finite force sample leaves vz at zero and the contact state as it was.

    out.vz         = vz;
    out.in_contact = in_contact_;

    // 5 — Assemble the full task-frame twist. This is the one place the five
    //     policy channels and the reflex channel meet.
    Eigen::Matrix<double, 6, 1> twist_task;
    twist_task << action.vx, action.vy, vz,      // linear  [m/s]
                  action.wx, action.wy, action.wz;  // angular [rad/s]

    // 6 — Position, BASE frame, for the workspace test in step 9.
    const Eigen::Vector3d p_base = kin_.getPosition(T_base_tool);

    // 7 — Site 2a: speed limits in the TASK frame. Task vz is the contact
    //     normal and is left out of the tangential norm: Site 1 already bounds
    //     the force that drives it, and two limiters in series on one axis work
    //     against each other. A non-finite component zeroes the whole twist.
    const VelocityFilterResult vel = filter_.clipVelocity(twist_task);

    // 8 — Task frame to base frame. Both halves rotate by the same matrix:
    //     angular velocity is a vector and transforms like one. Rotating only
    //     the linear half is a silent failure — the arm would travel correctly
    //     and turn wrongly, with nothing reported.
    Eigen::Matrix<double, 6, 1> twist_rotated;
    twist_rotated.head<3>() = R_base_task_ * vel.twist.head<3>();
    twist_rotated.tail<3>() = R_base_task_ * vel.twist.tail<3>();

    // 9 — Site 2b: workspace box in the BASE frame, against the base-frame
    //     position from step 6. Last resort on all three linear axes: if the
    //     tool is outside the box, an outward component is zeroed even when it
    //     carries part of the reflex vz.
    const WorkspaceFilterResult ws = filter_.clipWorkspace(twist_rotated, p_base);
    const Eigen::Matrix<double, 6, 1>& twist_base = ws.twist;

    // 10 — Jacobian at the measured configuration, not the commanded one. The
    //     servo lags the command, and once there is contact the arm is pushed
    //     off its reference, so the commanded pose describes an arm that is not
    //     there.
    const Eigen::Matrix<double, 6, 7> J = kin_.computeJacobian(q_meas);

    // 11 — Singularity monitor. Reported every cycle whether or not the solve
    //      succeeds, so a run that fails still shows how close to singular it was.
    out.w = kin_.manipulability(J);

    // 12 — Damped least squares: the joint velocities that best produce the
    //      requested twist, damped so that approaching a singularity costs
    //      accuracy instead of producing enormous joint speeds.
    const DlsResult dls = kin_.solveDLS(J, twist_base, lambda_);
    if (!dls.ok) {
        return out;   // hold: integrator untouched, previous target re-sent
    }

    // 13 — Limit joint velocity. The whole seven-vector scales by one factor;
    //      clipping joints individually would bend the Cartesian direction of
    //      the motion, while scaling only slows it down along the same path.
    const Eigen::Matrix<double, kNumJoints, 1> q_send_eig(q_send_.data());
    const JointFilterResult joint = filter_.clipJoint(dls.qdot, q_send_eig);

    last_pos_refused_mask_ = joint.pos_refused_mask;
    // 14 — Advance the target from the PREVIOUS TARGET, never from the measured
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
