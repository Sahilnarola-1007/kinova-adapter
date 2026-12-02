// =============================================================================
// kinova_py — pybind11 module over the C++ control chain
// =============================================================================
// A thin binding: every call lands in the same compiled ControlCycle,
// SafetyFilter and KinovaKinematics code the arm runs. Nothing is re-implemented
// here, and no value is converted on the way through: radians, newtons, metres
// and seconds in and out, with the frames the C++ headers state.
//
// std::array and Eigen types cross the boundary through pybind11/stl.h and
// pybind11/eigen.h, so a joint vector is a Python list and a 3-vector or 3x3
// rotation is a numpy array. Those conversions COPY: assigning to an element of
// a returned array changes the copy, never the C++ object.
//
// ControlCycle's constructor is bound without defaults; kDefaultLambda and
// kDefaultToolOffsetZ are bound instead, so a Python caller passes the C++
// value by name rather than writing a second literal.
// =============================================================================

#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include "kinova_kinematics/KinovaKinematics.hpp"
#include "kinova_kinematics/SafetyFilter.hpp"
#include "kinova_lowlevel/ControlCycle.hpp"
#include "kinova_lowlevel/GravityCompensator.hpp"
#include "kinova_lowlevel/LoopConstants.hpp"
#include "kinova_lowlevel/PhaseDetector.hpp"
#include "kinova_lowlevel/SurfaceTaskSource.hpp"
#include "kinova_sim/SensorToTool.hpp"

namespace py = pybind11;
namespace kl = kinova_lowlevel;
namespace ks = kinova_sim;

// Built as kinova_py._kinova_py; the package __init__ re-exports it, so callers
// write `import kinova_py` and the package can also carry pure-Python modules.
PYBIND11_MODULE(_kinova_py, m)
{
    m.doc() = "The C++ control chain (ControlCycle, SafetyBounds, loop constants, "
              "sensor-to-tool map), driven from Python.";

    // ── SafetyBounds ─────────────────────────────────────────────────────────
    py::class_<SafetyBounds>(m, "SafetyBounds",
                             "Safety limits for all three filter sites; defaults are the C++ header values.")
        .def(py::init<>())
        .def_readwrite("f_n_max", &SafetyBounds::f_n_max,
                       "[N] Site 1 cap on the desired normal force, along the contact normal.")
        .def_readwrite("v_tan_max", &SafetyBounds::v_tan_max,
                       "[m/s] Site 2a cap on the tangential speed, TASK frame.")
        .def_readwrite("omega_max", &SafetyBounds::omega_max,
                       "[rad/s] Site 2a cap on the angular speed, TASK frame.")
        .def_readwrite("ws_x_min", &SafetyBounds::ws_x_min, "[m] Site 2b workspace box, BASE frame.")
        .def_readwrite("ws_x_max", &SafetyBounds::ws_x_max, "[m] Site 2b workspace box, BASE frame.")
        .def_readwrite("ws_y_min", &SafetyBounds::ws_y_min, "[m] Site 2b workspace box, BASE frame.")
        .def_readwrite("ws_y_max", &SafetyBounds::ws_y_max, "[m] Site 2b workspace box, BASE frame.")
        .def_readwrite("ws_z_min", &SafetyBounds::ws_z_min, "[m] Site 2b workspace box, BASE frame.")
        .def_readwrite("ws_z_max", &SafetyBounds::ws_z_max, "[m] Site 2b workspace box, BASE frame.")
        .def_readwrite("joint_vel_max", &SafetyBounds::joint_vel_max,
                       "[rad/s] Site 3 per-joint velocity caps, 7 entries.")
        .def_readwrite("joint_pos_min", &SafetyBounds::joint_pos_min,
                       "[rad] Site 3 per-joint lower limits, 7 entries; -1e9 marks a continuous joint.")
        .def_readwrite("joint_pos_max", &SafetyBounds::joint_pos_max,
                       "[rad] Site 3 per-joint upper limits, 7 entries; 1e9 marks a continuous joint.")
        .def_readwrite("pos_lookahead_dt", &SafetyBounds::pos_lookahead_dt,
                       "[s] Site 3 position-refusal lookahead, one loop period.");

    // ── InterventionCounter ──────────────────────────────────────────────────
    py::class_<InterventionCounter>(m, "InterventionCounter",
                                    "Cumulative safety-filter interventions over the run, one count per bound.")
        .def_readonly("force_scaled", &InterventionCounter::force_scaled,
                      "Site 1 desired-force scalings.")
        .def_readonly("v_tan_scaled", &InterventionCounter::v_tan_scaled,
                      "Site 2a tangential-speed scalings.")
        .def_readonly("omega_scaled", &InterventionCounter::omega_scaled,
                      "Site 2a angular-speed scalings.")
        .def_readonly("workspace_refused", &InterventionCounter::workspace_refused,
                      "Site 2b workspace refusals.")
        .def_readonly("joint_vel_scaled", &InterventionCounter::joint_vel_scaled,
                      "Site 3 joint-velocity scalings.")
        .def_readonly("joint_pos_refused", &InterventionCounter::joint_pos_refused,
                      "Site 3 joint-position refusals.")
        .def_readonly("non_finite_rejected", &InterventionCounter::non_finite_rejected,
                      "Non-finite inputs rejected at any site.");

    // ── Action ───────────────────────────────────────────────────────────────
    py::class_<kl::Action>(m, "Action",
                           "One policy action, TASK frame; no vz, the reflex owns the contact normal.")
        .def(py::init<>())
        .def_readwrite("f_des", &kl::Action::f_des, "[N] desired force along the contact normal.")
        .def_readwrite("vx", &kl::Action::vx, "[m/s] TASK frame.")
        .def_readwrite("vy", &kl::Action::vy, "[m/s] TASK frame.")
        .def_readwrite("wx", &kl::Action::wx, "[rad/s] TASK frame.")
        .def_readwrite("wy", &kl::Action::wy, "[rad/s] TASK frame.")
        .def_readwrite("wz", &kl::Action::wz, "[rad/s] TASK frame.");

    // ── CycleResult ──────────────────────────────────────────────────────────
    py::class_<kl::CycleResult>(m, "CycleResult", "What one control cycle produces.")
        .def_readonly("q_send", &kl::CycleResult::q_send,
                      "[rad] commanded joint positions, 7 entries; the previous target when ik_ok is False.")
        .def_readonly("w", &kl::CycleResult::w,
                      "Manipulability; NaN if the Jacobian was non-finite.")
        .def_readonly("ik_ok", &kl::CycleResult::ik_ok,
                      "False when the DLS solve produced nothing usable.")
        .def_readonly("vz", &kl::CycleResult::vz,
                      "[m/s] TASK-z velocity chosen by the contact switch, before the safety filter.")
        .def_readonly("in_contact", &kl::CycleResult::in_contact,
                      "Contact state after this cycle's force sample.")
        .def_readonly("f_n", &kl::CycleResult::f_n,
                      "[N] measured force along the TASK-frame contact normal, positive = pressing; NaN if non-finite.");

    // ── ControlCycle ─────────────────────────────────────────────────────────
    // "lambda" is a Python keyword, so the argument is named lambda_.
    py::class_<kl::ControlCycle>(m, "ControlCycle",
                                 "The per-cycle control chain: radians in, radians out, no clock.")
        .def(py::init<const std::array<double, kl::kNumJoints>&, const SafetyBounds&, double, double>(),
             py::arg("q_init"), py::arg("bounds"), py::arg("lambda_"), py::arg("tool_offset_z"),
             "q_init [rad] seeds the integrator; lambda_ is the DLS damping; tool_offset_z [m] flange to tip.")
        .def("step", &kl::ControlCycle::step,
             py::arg("q_meas"), py::arg("action"), py::arg("f_tool"), py::arg("dt"),
             "One cycle: q_meas [rad] wrapped to (-pi, pi], action TASK frame, "
             "f_tool [N] ON the tool in the computeFK TOOL frame (pressing -> negative z), dt [s].")
        .def("setTaskFrame", &kl::ControlCycle::setTaskFrame, py::arg("R_base_task"),
             "Set R_base_task, the rotation carrying TASK axes into BASE coordinates; task +z presses into the target.")
        .def("taskFrame", &kl::ControlCycle::taskFrame,
             "R_base_task as last set: TASK axes in BASE coordinates (identity by default).")
        .def("measuredNormalForce", &kl::ControlCycle::measuredNormalForce,
             py::arg("q"), py::arg("f_tool"),
             "[N] force along TASK +z at q [rad] from f_tool [N, computeFK TOOL frame], positive = pressing.")
        .def("inContact", &kl::ControlCycle::inContact,
             "True while the measured force says the tool is touching the surface.")
        .def("interventions", &kl::ControlCycle::interventions,
             "Snapshot of the cumulative safety interventions over the run.")
        .def("lastPosRefusedMask", &kl::ControlCycle::lastPosRefusedMask,
             "Joints position-refused at Site 3 in the last step(); bit j = joint j.")
        .def("setReflexGains", &kl::ControlCycle::setReflexGains, py::arg("kp"), py::arg("ki"),
             "Reflex gains: kp [m/s per N], ki [m/s per N.s].")
        .def("setApproachSpeed", &kl::ControlCycle::setApproachSpeed, py::arg("v"),
             "[m/s] approach speed along TASK +z (into the surface) while not in contact.");

    m.attr("kDefaultLambda")      = kl::kDefaultLambda;
    m.attr("kDefaultToolOffsetZ") = kl::kDefaultToolOffsetZ;

    // ── KinovaKinematics ─────────────────────────────────────────────────────
    // The OBS-side calls the observation is built from, so it reads the same
    // kinematic model the controller runs, never a simulator pose. tool_offset_z
    // is required here, as with ControlCycle.
    py::class_<KinovaKinematics>(m, "KinovaKinematics",
                                 "Gen3 forward kinematics and Jacobian, classical DH, BASE frame.")
        .def(py::init<double>(), py::arg("tool_offset_z"),
             "tool_offset_z [m] along the last frame's z, flange to the tip computeFK reports.")
        .def("computeFK", &KinovaKinematics::computeFK, py::arg("q"),
             "q [rad], 7 entries -> (4, 4) pose of the tool tip in the BASE frame, translation [m].")
        .def("getPosition", &KinovaKinematics::getPosition, py::arg("T"),
             "(4, 4) transform -> (3,) translation [m], in the transform's frame (BASE for computeFK).")
        .def("getRotation", &KinovaKinematics::getRotation, py::arg("T"),
             "(4, 4) transform -> (3, 3) rotation; for computeFK, R_base_tool (TOOL axes in BASE coordinates).")
        .def("computeJacobian", &KinovaKinematics::computeJacobian, py::arg("q"),
             "q [rad], 7 entries -> (6, 7) geometric Jacobian of the tool tip, BASE frame, forward "
             "finite difference: rows 0-2 linear [m/rad], rows 3-5 angular [rad/rad].")
        .def("getToolOffsetZ", &KinovaKinematics::getToolOffsetZ, "[m] as constructed.");

    // ── GravityCompensator ───────────────────────────────────────────────────
    // The C++ calls report a refusal as false and leave their output untouched;
    // here a refusal is None, so a caller cannot read a stale wrench as a fresh
    // one. A bad constructor parameter raises ValueError (std::invalid_argument).
    // g has no default here, as with ControlCycle: the caller states it.
    py::class_<kl::GravityCompensator>(m, "GravityCompensator",
                                       "Removes the tool's weight and the tare bias from the raw wrench, TOOL frame.")
        .def(py::init<double, const Eigen::Vector3d&, double>(),
             py::arg("mass_kg"), py::arg("cog_tool_m"), py::arg("g"),
             "mass_kg [kg] >= 0 distal to the sensor; cog_tool_m [m] TOOL frame, from the sensor's "
             "tool-side face; g [m/s^2] > 0. Raises ValueError otherwise.")
        .def("gravityWrench", &kl::GravityCompensator::gravityWrench, py::arg("R_base_tool"),
             "[F; tau] (6,) [N, N.m] of the tool's weight, TOOL frame, at R_base_tool (3, 3).")
        .def("tare",
             [](kl::GravityCompensator& gc, const std::vector<kl::Wrench6>& raw,
                const Eigen::Matrix3d& R_base_tool) -> py::object {
                 if (!gc.tare(raw, R_base_tool)) return py::none();
                 return py::cast(gc.bias());
             },
             py::arg("raw"), py::arg("R_base_tool"),
             "Store bias = mean(raw) - gravityWrench(R); raw is a list of (6,) wrenches, TOOL frame. "
             "Returns the bias (6,), or None if refused (empty or non-finite input).")
        .def("tareAt",
             [](kl::GravityCompensator& gc, const std::vector<kl::Wrench6>& raw,
                const std::array<double, kl::kNumJoints>& q_meas) -> py::object {
                 if (!gc.tareAt(raw, q_meas)) return py::none();
                 return py::cast(gc.bias());
             },
             py::arg("raw"), py::arg("q_meas"),
             "tare() at the rotation computeFK(q_meas) reports; q_meas [rad], 7 entries.")
        .def("compensate",
             [](const kl::GravityCompensator& gc, const kl::Wrench6& raw,
                const Eigen::Matrix3d& R_base_tool) -> py::object {
                 kl::Wrench6 out;
                 if (!gc.compensate(raw, R_base_tool, out)) return py::none();
                 return py::cast(out);
             },
             py::arg("raw"), py::arg("R_base_tool"),
             "raw - gravityWrench(R) - bias, (6,) TOOL frame; None before a tare or on non-finite input.")
        .def("compensateAt",
             [](const kl::GravityCompensator& gc, const kl::Wrench6& raw,
                const std::array<double, kl::kNumJoints>& q_meas) -> py::object {
                 kl::Wrench6 out;
                 if (!gc.compensateAt(raw, q_meas, out)) return py::none();
                 return py::cast(out);
             },
             py::arg("raw"), py::arg("q_meas"),
             "compensate() at the rotation computeFK(q_meas) reports; q_meas [rad], 7 entries.")
        .def("bias", &kl::GravityCompensator::bias,
             "[F; tau] (6,) stored by the last successful tare, TOOL frame; zeros before.")
        .def("tared", &kl::GravityCompensator::tared, "True after a successful tare.")
        .def("mass", &kl::GravityCompensator::mass, "[kg]")
        .def("g", &kl::GravityCompensator::g, "[m/s^2]");

    // ── PhaseDetector ────────────────────────────────────────────────────────
    // lead_m and seat_m have no C++ default, so the PhaseParams constructor takes
    // them; every other field starts at its C++ default and is read/write.
    py::enum_<kl::Phase>(m, "Phase", "Insertion phase; the value is the index in the observation's one-hot.")
        .value("APPROACH", kl::Phase::APPROACH)
        .value("CONTACT", kl::Phase::CONTACT)
        .value("INSERT", kl::Phase::INSERT)
        .value("SEATED", kl::Phase::SEATED);
    m.attr("kNumPhases") = kl::kNumPhases;

    py::class_<kl::PhaseParams>(m, "PhaseParams", "PhaseDetector parameters; lengths [m], counts [cycles].")
        .def(py::init([](double lead_m, double seat_m) { return kl::PhaseParams{lead_m, seat_m}; }),
             py::arg("lead_m"), py::arg("seat_m"),
             "lead_m, seat_m [m] per plug; the other fields take their defaults.")
        .def_readwrite("lead_m", &kl::PhaseParams::lead_m, "[m] longest minus shortest prong, >= 0.")
        .def_readwrite("seat_m", &kl::PhaseParams::seat_m, "[m] longest prong length.")
        .def_readwrite("insert_margin_m", &kl::PhaseParams::insert_margin_m, "[m] past lead to enter INSERT.")
        .def_readwrite("insert_hyst_m", &kl::PhaseParams::insert_hyst_m,
                       "[m]; INSERT is left below lead + insert_margin - insert_hyst.")
        .def_readwrite("seat_tol_m", &kl::PhaseParams::seat_tol_m, "[m] short of seat that counts as SEATED.")
        .def_readwrite("contact_on_cycles", &kl::PhaseParams::contact_on_cycles, "[cycles] APPROACH -> CONTACT.")
        .def_readwrite("contact_off_cycles", &kl::PhaseParams::contact_off_cycles, "[cycles] CONTACT -> APPROACH.")
        .def_readwrite("insert_cycles", &kl::PhaseParams::insert_cycles,
                       "[cycles] CONTACT -> INSERT and INSERT -> CONTACT.")
        .def_readwrite("seat_cycles", &kl::PhaseParams::seat_cycles, "[cycles] INSERT -> SEATED.");

    py::class_<kl::PhaseDetector>(m, "PhaseDetector",
                                  "Debounced insertion phase from the contact switch and the insertion depth.")
        .def(py::init<const kl::PhaseParams&>(), py::arg("params"),
             "Starts in APPROACH. Raises ValueError on lead < 0, seat <= lead + insert_margin + seat_tol, "
             "a non-finite value or a cycle count of 0.")
        .def("update", &kl::PhaseDetector::update, py::arg("in_contact"), py::arg("depth_m"),
             "One call per 1 kHz cycle. in_contact = ControlCycle's contact switch; depth_m [m] = tool_tip "
             "along TASK +z from the socket face, positive into the socket. Returns the phase after this cycle.")
        .def("phase", &kl::PhaseDetector::phase, "Current phase.")
        .def("contactEnteredThisCycle", &kl::PhaseDetector::contactEnteredThisCycle,
             "True only on the cycle CONTACT is entered from APPROACH (the task-frame freeze); "
             "never on INSERT -> CONTACT.");

    // ── Action sources ───────────────────────────────────────────────────────
    // ActionSource is bound without a constructor: it exists so ActionHolder
    // accepts any bound source. Subclassing it in Python would need a pybind11
    // trampoline, which is not provided.
    py::class_<kl::ActionSource>(m, "ActionSource",
                                 "Base of the C++ action sources; not subclassable from Python.")
        .def("at", &kl::ActionSource::at, py::arg("t"),
             "Action at t [s], derived from the cycle counter, never the wall clock.");

    py::class_<kl::SurfaceTaskProfile>(m, "SurfaceTaskProfile",
                                       "Timing and amplitude of the press-and-hold / press-and-wipe script.")
        .def(py::init<>())
        .def_readwrite("f_des_n", &kl::SurfaceTaskProfile::f_des_n, "[N] contact force to hold.")
        .def_readwrite("settle_s", &kl::SurfaceTaskProfile::settle_s, "[s] first contact -> wipe start.")
        .def_readwrite("wipe_periods", &kl::SurfaceTaskProfile::wipe_periods,
                       "Out-and-back strokes, whole periods.")
        .def_readwrite("wipe_period_s", &kl::SurfaceTaskProfile::wipe_period_s,
                       "[s] one out-and-back stroke.")
        .def_readwrite("stroke_m", &kl::SurfaceTaskProfile::stroke_m, "[m] excursion along TASK +x.")
        .def_readwrite("hold_after_s", &kl::SurfaceTaskProfile::hold_after_s, "[s] wipe end -> unload.");

    py::class_<kl::SurfaceTaskSource, kl::ActionSource>(m, "SurfaceTaskSource",
                                                        "Scripted press-and-hold or press-and-wipe; phases timed from first contact.")
        .def(py::init<const kl::SurfaceTaskProfile&, bool>(), py::arg("profile"), py::arg("wipe"),
             "wipe False = hold only, no tangential motion at any time.")
        .def("onContact", &kl::SurfaceTaskSource::onContact, py::arg("t"),
             "Report contact at t [s]; only the first call counts.")
        .def("wipeStart", &kl::SurfaceTaskSource::wipeStart, "[s] NaN until first contact.")
        .def("wipeEnd", &kl::SurfaceTaskSource::wipeEnd, "[s] NaN until first contact.")
        .def("unloadStart", &kl::SurfaceTaskSource::unloadStart, "[s] NaN until first contact.")
        .def("profile", &kl::SurfaceTaskSource::profile, "Copy of the profile it was built with.");

    // The holder keeps only a reference to its source, so keep_alive ties the
    // source's lifetime to the holder's.
    py::class_<kl::ActionHolder>(m, "ActionHolder",
                                 "The policy-rate boundary: one source action serves period_cycles cycles.")
        .def(py::init<const kl::ActionSource&, uint32_t, double>(),
             py::arg("src"), py::arg("period_cycles"), py::arg("dt_s"), py::keep_alive<1, 2>(),
             "period_cycles is an integer cycle count (0 is treated as 1); dt_s [s] converts cycles to t.")
        .def("value", &kl::ActionHolder::value, py::arg("cycle"),
             "Action for this cycle. Call exactly once per cycle, in order: on a period boundary "
             "it pulls a fresh action from the source.");

    // ── LoopConstants ────────────────────────────────────────────────────────
    m.attr("kLoopPeriodUs")       = kl::kLoopPeriodUs;
    m.attr("kDtS")                = kl::kDtS;
    m.attr("kPolicyPeriodCycles") = kl::kPolicyPeriodCycles;
    m.attr("kWrenchStackSpacingCycles") = kl::kWrenchStackSpacingCycles;
    m.attr("kGapAbortDeg")        = kl::kGapAbortDeg;
    m.attr("kHoldAbortCycles")    = kl::kHoldAbortCycles;
    m.attr("kForceOverloadN")     = kl::kForceOverloadN;

    m.def("gateTangentialChannels", &kl::gateTangentialChannels,
          py::arg("action"), py::arg("in_contact"),
          "Zero the TASK-frame vx, vy, wx, wy, wz of action in place when not in contact; f_des untouched.");
    m.def("overloadTripped", &kl::overloadTripped, py::arg("f_n_meas"),
          "True when a finite measured normal force [N] exceeds kForceOverloadN.");

    // ── SensorToTool ─────────────────────────────────────────────────────────
    py::class_<ks::ToolWrench>(m, "ToolWrench",
                               "Force [N] and torque [N.m] ON the tool, computeFK TOOL frame, raw sign.")
        .def_readonly("force", &ks::ToolWrench::force, "[N] TOOL frame.")
        .def_readonly("torque", &ks::ToolWrench::torque, "[N.m] TOOL frame.");

    m.def("sensorToTool", &ks::sensorToTool, py::arg("f_raw"), py::arg("t_raw"),
          "ft_site reading [N, N.m] in the site's axes -> ToolWrench ON the tool, TOOL frame: -Rz(-90 deg) applied to each.");
}
