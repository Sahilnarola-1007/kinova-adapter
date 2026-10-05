// =============================================================================
// step1_loop — Block A, Step 1. The 1 kHz loop: transport, pacing, logging.
// =============================================================================
// Scope: ACTION side only. clipForce(0.0) and the pass-through reflex are
// WIRED IN inside ControlCycle, not stubbed out, so the recorded p99.9 is the
// true per-cycle cost and Step 2 is a body swap inside a measured budget.
//
// What lives here and what does not
//   HERE   transport, session, absolute-time pacing, deadline accounting,
//          SIGINT, the single rad->deg conversion, the GAP test, the HOLD
//          branch and its counter, CSV assembly.
//   THERE  (ControlCycle) the whole control chain, in radians, start to finish.
//
// The split is mechanism vs policy: ControlCycle MEASURES and reports plain
// numbers (ik_ok, w); this binary owns the thresholds and the decision to
// abort. Thresholds are tuning and change constantly — changing one must not
// force a retest of the math library.
//
// THE GAP IS COMPUTED EXACTLY ONCE, HERE. In degrees, wrapped on the circle,
// from the q_send_deg array stage 6 already built. ControlCycle deliberately
// returns no gap metric: a second computation in the library would be a second
// convention (radians, on the line, unwrapped), and the two would drift apart
// without either one failing a test.
//
// TWO INDEPENDENT GUARDS, two different failure modes:
//   HOLD counter  N consecutive IK failures  -> our math cannot produce a target
//   GAP abort     |q_send - q_meas| too big  -> our math is fine, the ARM is not
// Either can fire without the other.
//
// HOLD INVARIANT — spans this file and ControlCycle, enforced by neither.
// This binary holds by leaving q_send_deg untouched. ControlCycle holds by not
// advancing its internal q_send_. BOTH must happen on the same cycle. If
// ControlCycle integrates before it knows ik_ok, its q_send_ runs ahead of the
// q_send_deg actually commanded, the two never resync (a commanded-anchored
// integrator has no feedback path back to the wire), and the first good cycle
// after the HOLD emits a step discontinuity equal to the whole accumulated
// drift. See stage 11 of the ledger in ControlCycle.cpp.
//
// Build:  mock      -DUSE_KORTEX_MOCK=ON  into build/ and install/
//         hardware  -DUSE_KORTEX_MOCK=OFF into build_hw/ and install_hw/
//         always    -DCMAKE_BUILD_TYPE=RelWithDebInfo (every recorded timing
//                   number is RelWithDebInfo; a Debug comparison is meaningless)
//
// Run (Step 1 definition of done):
//         chrt -f 80 taskset -c 2 ./step1_loop
// Without SCHED_FIFO and CPU pinning the cycle-time stddev was ~284 us and the
// outliers were thread wake-up delays, not wire latency. You would be measuring
// Linux, not this code.
// =============================================================================

#include "kinova_lowlevel/ActionSource.hpp"
#include "kinova_lowlevel/ControlCycle.hpp"
#include "kinova_lowlevel/CsvLogger.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#ifdef USE_KORTEX_MOCK
#include "kinova_wrapper/kortex_mock.hpp"
#else
// POSIX socket headers MUST precede the Kortex headers. The SDK's OS detection
// fails on Ubuntu 24.04 / GCC 13 ("#warning Unknown OS type!") and then never
// includes these itself, leaving sockaddr_in incomplete.
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include <KDetailedException.h>
#include <BaseClientRpc.h>
#include <BaseCyclicClientRpc.h>
#include <SessionManager.h>
#include <RouterClient.h>
#include <TransportClientTcp.h>
#include <TransportClientUdp.h>

namespace k_api = Kinova::Api;
#endif

namespace kl = kinova_lowlevel;

// =============================================================================
// Configuration
// =============================================================================
namespace {

constexpr const char* kIpAddress   = "192.168.1.10";
constexpr uint32_t    kTcpPort     = 10000;
constexpr uint32_t    kUdpPort     = 10001;   // real-time cyclic path

constexpr double      kLoopPeriodUs = 1000.0;
constexpr double      kDtS          = kLoopPeriodUs * 1e-6;
constexpr uint64_t    kNumCycles    = 60000;  // 60 s at 1 kHz

// Policy-rate boundary, in CYCLES. Integer by design — see ActionSource.hpp.
// 77 cycles = 12.987 Hz. [OPEN — Step 2 decision]
constexpr uint32_t    kPolicyPeriodCycles = 77;

// --- GAP abort [deg] ---
// Carried over from the K-measurement rig, where it was derived on hardware:
// steady-state gap ~0.10 deg, startup transient peak ~0.66 deg (measured, n=3).
// The transient is the binding constraint. 1.5 deg is ~2.3x it. Sizing this too
// LOW silently re-creates the Step 5a amplitude leak, because any threshold
// below the legitimate gap caps velocity at K*threshold.
constexpr double      kGapAbortDeg = 1.5;

// --- HOLD abort [consecutive cycles] ---
// Counts CONSECUTIVE IK FAILURES, not arm motion. Resets to zero on any good
// cycle. tau = 1/K ~ 15.7 ms ~ 16 cycles, so the arm needs ~3 tau (~48 cycles)
// to settle onto a frozen target; a threshold below that would abort while the
// arm is still physically reacting to the HOLD. 64 = 4 tau, and 64 ms is still
// well inside a tolerable blind window.
//
// tau is [INFERRED] from hardware — joint 7 only, n=3 — not a Kortex spec, and
// 64 is a reasoned guess. hold_run is logged every cycle precisely so this can
// be replaced by the observed distribution after Step 3.
constexpr uint32_t    kHoldAbortCycles = 64;

// --- Which joints are continuous rotation ---
// D-27 WARNING: this is yet another copy of information that already exists in
// KinovaKinematics.cpp, SafetyFilter.hpp, KinovaInterface.hpp and the mock. The
// manifest must collapse all of them. It is here only because the wrap seam
// needs it and the manifest does not exist yet.
constexpr bool kIsContinuous[kl::kNumJoints] = {
    true, false, true, false, true, false, true   // J1,J3,J5,J7 continuous
};

constexpr double kRadToDeg = 57.29577951308232;

std::atomic<bool> g_running{true};
void signal_handler(int) { g_running.store(false); }

// -----------------------------------------------------------------------------
// Wrap helpers — the q_send / q_meas seam.
// -----------------------------------------------------------------------------
// q_send counts on the LINE (a commanded-anchor integrator accumulates without
// bound). q_meas reports on the CIRCLE ([0,360) for continuous joints, MEASURED
// on the Web App; the cyclic-API path is still UNVERIFIED — Kinova support Q3).
// So q_send - q_meas jumps ~360 at the seam and the raw difference is
// meaningless. Wrap the DIFFERENCE before testing it, on all seven joints, one
// code path, no per-joint branch.
double wrapDiffDeg(double d) {
    d = std::fmod(d + 180.0, 360.0);
    if (d <= 0.0) d += 360.0;
    return d - 180.0;                     // lands in (-180, +180]
}

// Until Kinova answers Q2 (does the firmware accept a position target beyond
// 360 on a continuous joint?), send the WRAPPED value. It is the only choice
// valid under all three possible firmware behaviours.
double wrapDeg360(double a) {
    double w = std::fmod(a, 360.0);
    if (w < 0.0) w += 360.0;
    return w;
}

// -----------------------------------------------------------------------------
// Per-cycle record — a POD, so the loop never allocates.
// -----------------------------------------------------------------------------
// Formatting strings inside a 1 kHz loop puts heap allocation in the cycle
// budget. The vector is reserved up front, push_back is a copy, and every row
// is formatted after the run.
enum class HoldReason : uint8_t { kNone = 0, kIkFail = 1, kNonFiniteJ = 2 };

struct Sample {
    double   cycle_dt_us;
    double   work_dt_us;      // time inside Refresh() only — the UDP round-trip
    double   e2e_us;          // cycle start to end of our work
    double   f_des, vx, vy, wx, wy, wz;
    double   w_manip;
    double   max_gap_deg;
    uint32_t hold_run;
    uint8_t  hold_reason;
    double   q_send_deg[kl::kNumJoints];
    double   q_meas_deg[kl::kNumJoints];
};

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    size_t idx = static_cast<size_t>(std::ceil(p * static_cast<double>(v.size())));
    if (idx == 0) idx = 1;
    if (idx > v.size()) idx = v.size();
    return v[idx - 1];
}

}  // namespace

// =============================================================================
int main() {
    std::signal(SIGINT, signal_handler);

#ifdef USE_KORTEX_MOCK
    // Pessimistic defaults: feedback is one cycle stale, firmware enforces no
    // joint limits, continuous joints wrap. A loop correct under these is
    // correct under the optimistic readings; the reverse does not hold.
    k_api::mock_control::set_feedback_pre_step(true);
    k_api::mock_control::set_enforce_joint_limits(false);
    k_api::mock_control::set_wrap_positions(true);
    k_api::mock_control::set_check_command_id(true);   // catch a missed id bump
    std::cout << "step1_loop: MOCK build\n";
#else
    std::cout << "step1_loop: HARDWARE build\n";
#endif

    // --- Transports: Base services on TCP, BaseCyclic on UDP ---
    auto transport_tcp = std::make_unique<k_api::TransportClientTcp>();
    auto transport_udp = std::make_unique<k_api::TransportClientUdp>();

    auto on_error = [](k_api::KError err) {
        std::cerr << "[Kortex error] " << err.toString() << std::endl;
    };

    auto router_tcp = std::make_unique<k_api::RouterClient>(transport_tcp.get(), on_error);
    auto router_udp = std::make_unique<k_api::RouterClient>(transport_udp.get(), on_error);

    try {
        transport_tcp->connect(kIpAddress, kTcpPort);
        transport_udp->connect(kIpAddress, kUdpPort);
    } catch (std::exception& e) {
        std::cerr << "Connection failed: " << e.what() << "\n"
                  << "  1. Arm powered and reachable at " << kIpAddress << "?\n"
                  << "  2. Any other session holding the arm?" << std::endl;
        return 1;
    }

    // P2 rule: BOTH timeouts, or real sessions die silently.
    auto session_info = k_api::Session::CreateSessionInfo();
    session_info.set_username("admin");
    session_info.set_password("admin");
    session_info.set_session_inactivity_timeout(60000);
    session_info.set_connection_inactivity_timeout(2000);

    auto session_tcp = std::make_unique<k_api::SessionManager>(router_tcp.get());
    auto session_udp = std::make_unique<k_api::SessionManager>(router_udp.get());
    session_tcp->CreateSession(session_info);
    session_udp->CreateSession(session_info);

    auto base        = std::make_unique<k_api::Base::BaseClient>(router_tcp.get());
    auto base_cyclic = std::make_unique<k_api::BaseCyclic::BaseCyclicClient>(router_udp.get());

    try {
        base->ClearFaults();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    } catch (k_api::KDetailedException& ex) {
        std::cerr << "Warning: ClearFaults: " << ex.what() << std::endl;
    }

    // =========================================================================
    // Mandatory startup order — the firmware watchdog is not user-configurable.
    //   1. RefreshFeedback()          seed the command from current state
    //   2. SetServoingMode(LOW_LEVEL) the watchdog starts counting HERE
    //   3. enter the loop immediately any delay faults the arm
    // Everything that can be done before (2) is done before (2). That includes
    // every allocation below.
    // =========================================================================
    auto feedback_init = base_cyclic->RefreshFeedback();

    std::array<double, kl::kNumJoints> q0_rad{};
    k_api::BaseCyclic::Command command;
    command.set_frame_id(0);
    for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
        const double q_deg = feedback_init.actuators(static_cast<int>(i)).position();
        q0_rad[i] = q_deg / kRadToDeg;
        command.add_actuators();
        command.mutable_actuators(static_cast<int>(i))->set_command_id(0);
        command.mutable_actuators(static_cast<int>(i))->set_position(q_deg);
    }

    // SafetyBounds default-constructed = the D-09 values in SafetyFilter.hpp.
    // When the manifest exists (Step 6) these come from it, not from a default.
    const SafetyBounds  bounds{};
    kl::ControlCycle    cycle_chain(q0_rad, bounds);
    kl::ScriptedSource  source;
    kl::ActionHolder    holder(source, kPolicyPeriodCycles, kDtS);

    std::vector<Sample> samples;
    samples.reserve(kNumCycles);

    std::array<double, kl::kNumJoints> q_meas_rad{};
    std::array<double, kl::kNumJoints> q_send_deg{};
    std::array<double, kl::kNumJoints> q_meas_deg{};
    for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
        q_send_deg[i] = feedback_init.actuators(static_cast<int>(i)).position();
    }

    uint32_t hold_run = 0, hold_run_max = 0;
    uint64_t missed_deadlines = 0, hold_cycles = 0;
    bool     aborted = false;
    std::string abort_reason;

    std::cout << "Starting " << kNumCycles << " cycles (~"
              << kNumCycles / 1000 << " s), policy period "
              << kPolicyPeriodCycles << " cycles ("
              << 1000.0 / kPolicyPeriodCycles << " Hz)\n" << std::endl;

    // --- Enter low-level servoing. Watchdog live after this call. ---
    auto servoing_mode = k_api::Base::ServoingModeInformation();
    servoing_mode.set_servoing_mode(k_api::Base::ServoingMode::LOW_LEVEL_SERVOING);
    base->SetServoingMode(servoing_mode);

    auto t_next = std::chrono::steady_clock::now();
    auto t_prev = t_next;

    for (uint64_t cycle = 0; cycle < kNumCycles && g_running.load(); ++cycle) {
        const auto t_start = std::chrono::steady_clock::now();
        const double cycle_dt = (cycle == 0)
            ? 0.0
            : std::chrono::duration<double, std::micro>(t_start - t_prev).count();
        t_prev = t_start;

        Sample s{};
        s.cycle_dt_us = cycle_dt;

        try {
            // ---- 1. Refresh: send last cycle's command, receive feedback ----
            // Bracket ONLY the API call. Widening this makes work_dt
            // incomparable to the ~350 us baseline.
            const auto t_w0 = std::chrono::steady_clock::now();
            auto feedback = base_cyclic->Refresh(command);
            const auto t_w1 = std::chrono::steady_clock::now();
            s.work_dt_us = std::chrono::duration<double, std::micro>(t_w1 - t_w0).count();

            // ---- 2. Observation: measured joint positions, deg -> rad ----
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                q_meas_deg[i] = feedback.actuators(static_cast<int>(i)).position();
                q_meas_rad[i] = q_meas_deg[i] / kRadToDeg;
            }

            // ---- 3. Action, held across the policy period ----
            const kl::Action action = holder.value(cycle);

            // ---- 4. The chain. Radians in, radians out. ----
            // f_n_meas = 0.0: no F/T sensor on this path yet. The reflex is a
            // pass-through in Step 1 and ignores it. Step 2 wires the real
            // sensor in here, SIGN-CORRECTED at the adapter (positive = pushing
            // into the surface), never negated inside ControlCycle.
            constexpr double kNoContactN = 0.0;
            const kl::CycleResult r =
                cycle_chain.step(q_meas_rad, action, kNoContactN, kDtS);

            // ---- 5. HOLD branch — a PER-CYCLE BRANCH, never a latching state.
            // A state would be a second thing the loop can be IN, and the D-02
            // phase encoding assumes exactly one phase variable. The counter is
            // not a state: it is an observation about consecutive cycles.
            const bool j_non_finite = std::isnan(r.w);
            if (!r.ik_ok || j_non_finite) {
                // Nothing valid to send. Re-send the previous target: the arm's
                // target stops advancing, so the arm stops. q_send_deg is left
                // exactly as it was.
                ++hold_run;
                ++hold_cycles;
                hold_run_max = std::max(hold_run_max, hold_run);
                s.hold_reason = static_cast<uint8_t>(
                    j_non_finite ? HoldReason::kNonFiniteJ : HoldReason::kIkFail);

                if (hold_run >= kHoldAbortCycles) {
                    aborted = true;
                    abort_reason = "HOLD: " + std::to_string(hold_run)
                                 + " consecutive IK failures";
                }
            } else {
                hold_run = 0;
                s.hold_reason = static_cast<uint8_t>(HoldReason::kNone);
                // ---- 6. THE single rad -> deg site in the whole loop ----
                for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                    q_send_deg[i] = r.q_send[i] * kRadToDeg;
                }
            }

            // ---- 7. GAP test, in DEGREES, reusing the array just built ----
            // Wrap the DIFFERENCE, all seven joints, one code path.
            double max_gap = 0.0;
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                const double g = std::fabs(wrapDiffDeg(q_send_deg[i] - q_meas_deg[i]));
                max_gap = std::max(max_gap, g);
            }
            if (max_gap > kGapAbortDeg && !aborted) {
                aborted = true;
                abort_reason = "GAP: " + std::to_string(max_gap)
                             + " deg exceeds " + std::to_string(kGapAbortDeg)
                             + " deg — the reference has run away from the arm";
            }

            // ---- 8. Stage the command. It goes out on the NEXT Refresh. ----
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                const double target = kIsContinuous[i] ? wrapDeg360(q_send_deg[i])
                                                       : q_send_deg[i];
                command.mutable_actuators(static_cast<int>(i))->set_position(target);
            }
            command.set_frame_id(static_cast<uint32_t>(cycle + 1));
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                auto* a = command.mutable_actuators(static_cast<int>(i));
                a->set_command_id(a->command_id() + 1);
            }

            // ---- 9. Record ----
            s.f_des = action.f_des; s.vx = action.vx; s.vy = action.vy;
            s.wx = action.wx;       s.wy = action.wy; s.wz = action.wz;
            s.w_manip     = r.w;
            s.max_gap_deg = max_gap;
            s.hold_run    = hold_run;
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                s.q_send_deg[i] = q_send_deg[i];
                s.q_meas_deg[i] = q_meas_deg[i];
            }

        } catch (k_api::KDetailedException& ex) {
            aborted = true;
            abort_reason = std::string("Refresh threw: ") + ex.what();
        }

        const auto t_end = std::chrono::steady_clock::now();
        s.e2e_us = std::chrono::duration<double, std::micro>(t_end - t_start).count();
        samples.push_back(s);

        // A deadline miss is work finishing after this cycle's ABSOLUTE
        // deadline — not "cycle_dt looked big". Those differ, and only the
        // former is the thing Step 1 claims is zero.
        t_next += std::chrono::microseconds(static_cast<int64_t>(kLoopPeriodUs));
        if (t_end > t_next) {
            ++missed_deadlines;
            // Skip ahead rather than spiral: if we are more than a period late,
            // chasing every missed slot would queue a burst of zero-sleep
            // cycles and make the next measurements meaningless.
            while (t_next < t_end) {
                t_next += std::chrono::microseconds(static_cast<int64_t>(kLoopPeriodUs));
            }
        }

        if (aborted) {
            std::cerr << "\nABORT at cycle " << cycle << ": " << abort_reason << std::endl;
            break;
        }
        if (cycle % 10000 == 0) {
            std::cout << "[cycle " << cycle << "] gap=" << s.max_gap_deg
                      << " deg  w=" << s.w_manip
                      << "  work=" << s.work_dt_us << " us" << std::endl;
        }

        std::this_thread::sleep_until(t_next);
    }

    // =========================================================================
    // Shutdown
    // =========================================================================
    servoing_mode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    try { base->SetServoingMode(servoing_mode); }
    catch (std::exception& e) { std::cerr << "SetServoingMode: " << e.what() << std::endl; }

    std::vector<double> cyc, work, e2e, wman;
    cyc.reserve(samples.size()); work.reserve(samples.size());
    e2e.reserve(samples.size()); wman.reserve(samples.size());
    for (size_t i = 0; i < samples.size(); ++i) {
        if (i > 0) cyc.push_back(samples[i].cycle_dt_us);
        work.push_back(samples[i].work_dt_us);
        e2e.push_back(samples[i].e2e_us);
        if (std::isfinite(samples[i].w_manip)) wman.push_back(samples[i].w_manip);
    }

    std::cout << "\n========== STEP 1 SUMMARY ==========\n"
              << "  Cycles run:            " << samples.size() << "\n"
              << "  Missed deadlines:      " << missed_deadlines << "\n"
              << "  HOLD cycles:           " << hold_cycles << "\n"
              << "  Longest HOLD run:      " << hold_run_max
              << "  (abort threshold " << kHoldAbortCycles << ")\n"
              << "  Aborted:               " << (aborted ? abort_reason : "no") << "\n"
              << "  work_dt  p50 / p99.9:  " << percentile(work, 0.50)
              << " / " << percentile(work, 0.999) << " us\n"
              << "  e2e      p50 / p99.9:  " << percentile(e2e, 0.50)
              << " / " << percentile(e2e, 0.999) << " us\n"
              << "  cycle_dt p50 / p99.9:  " << percentile(cyc, 0.50)
              << " / " << percentile(cyc, 0.999) << " us\n"
              << "  w        min / p50:    " << (wman.empty() ? 0.0 : percentile(wman, 0.0))
              << " / " << (wman.empty() ? 0.0 : percentile(wman, 0.50)) << "\n"
              << "\n  NOT PUBLISHABLE until the 13 ns / 9 ns clock-floor\n"
              << "  conflict is resolved (Step 9 gate).\n"
              << "====================================\n";

    {
        std::string header =
            "cycle,cycle_dt_us,work_dt_us,e2e_us,f_des,vx,vy,wx,wy,wz,"
            "w_manip,max_gap_deg,hold_run,hold_reason";
        for (uint32_t i = 0; i < kl::kNumJoints; ++i) header += ",q_send_deg" + std::to_string(i);
        for (uint32_t i = 0; i < kl::kNumJoints; ++i) header += ",q_meas_deg" + std::to_string(i);

        kl::CsvLogger log("step1_loop.csv", header);
        log.reserve(samples.size());
        char buf[768];
        for (size_t i = 0; i < samples.size(); ++i) {
            const Sample& s = samples[i];
            int n = std::snprintf(buf, sizeof(buf),
                "%zu,%.1f,%.1f,%.1f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.9f,%.6f,%u,%u",
                i, s.cycle_dt_us, s.work_dt_us, s.e2e_us,
                s.f_des, s.vx, s.vy, s.wx, s.wy, s.wz,
                s.w_manip, s.max_gap_deg, s.hold_run,
                static_cast<unsigned>(s.hold_reason));
            for (uint32_t j = 0; j < kl::kNumJoints; ++j)
                n += std::snprintf(buf + n, sizeof(buf) - static_cast<size_t>(n), ",%.6f", s.q_send_deg[j]);
            for (uint32_t j = 0; j < kl::kNumJoints; ++j)
                n += std::snprintf(buf + n, sizeof(buf) - static_cast<size_t>(n), ",%.6f", s.q_meas_deg[j]);
            log.add(std::string(buf));
        }
    }

    session_tcp->CloseSession();
    session_udp->CloseSession();
    router_tcp->SetActivationStatus(false);
    router_udp->SetActivationStatus(false);
    transport_tcp->disconnect();
    transport_udp->disconnect();

    std::cout << "Clean shutdown." << std::endl;
    return aborted ? 1 : 0;
}
