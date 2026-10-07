// =============================================================================
// step1_loop — Block A, Step 1. The 1 kHz loop: transport, pacing, logging.
// =============================================================================
// Scope: ACTION side only. clipForce(0.0) and the pass-through reflex are
// WIRED IN inside ControlCycle, not stubbed out, so the recorded p99.9 is the
// true per-cycle cost and Step 2 is a body swap inside a measured budget.
//
// What lives here and what does not
//   HERE   transport, session, absolute-time pacing, deadline accounting,
//          SIGINT, the single rad->deg conversion, the wrapped/signed seam,
//          the GAP test, the HOLD branch and its counter, CSV assembly.
//   THERE  (ControlCycle) the whole control chain, in radians, start to finish.
//
// The split is mechanism vs policy: ControlCycle MEASURES and reports plain
// numbers (ik_ok, w); this binary owns the thresholds and the decision to
// abort. Thresholds are tuning and change constantly — changing one must not
// force a retest of the math library.
//
// ANGLE CONVENTIONS — the seam that cost a joint fault on 6 Oct 2026.
// Kortex reports and accepts positions WRAPPED to [0, 360). SafetyFilter's
// position limits are SYMMETRIC about zero (joint 4: +/-2.5800 rad). The two
// only compare correctly in the signed convention, so this file converts once
// on the way in (toSignedDeg) and once on the way out (wrapDeg360). Everything
// between — q_send_deg, ControlCycle's integrator, the filter — is signed.
//
// Getting this wrong is silent, not loud: a joint sitting above 180 deg looks
// to the filter like a joint far outside its positive limit and travelling
// back toward zero, so the directional refusal reads a real violation as a
// legitimate recovery and passes every cycle through. Joint 4 drove 4.6 deg
// past its limit that way with pos_refused_mask never leaving zero.
//
// THE GAP IS COMPUTED EXACTLY ONCE, HERE. In degrees, on the circle, from the
// q_send_deg array stage 6 already built. ControlCycle deliberately returns no
// gap metric: a second computation in the library would be a second
// convention, and the two would drift apart without either failing a test.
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
// drift.
//
// Build:  mock      -DUSE_KORTEX_MOCK=ON  into build/ and install/
//         hardware  -DUSE_KORTEX_MOCK=OFF into build_hw/ and install_hw/
//         always    -DCMAKE_BUILD_TYPE=RelWithDebInfo (every recorded timing
//                   number is RelWithDebInfo; a Debug comparison is meaningless)
//
// Run:    chrt -f 80 taskset -c 2 ./step1_loop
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

// Policy-rate boundary, in CYCLES rather than hertz — see ActionSource.hpp for
// why an integer count is the reproducible form. The value itself is a
// placeholder that exercises the holder; the rate the frozen policy runs at is
// settled when the policy exists.
constexpr uint32_t    kPolicyPeriodCycles = 77;

// --- GAP abort [deg] ---
// Derived on hardware from the single-joint servo rig: steady-state gap ~0.10
// deg, startup transient peak ~0.66 deg [MEASURED, joint 7, n=3]. The transient
// is the binding constraint and 1.5 deg is ~2.3x it. Measured again under
// commanded motion on 6 Oct 2026: max gap 0.30 deg, so ~5x margin at these
// velocities.
//
// Sizing this too LOW is the dangerous direction. Under a first-order servo the
// steady-state gap is proportional to commanded velocity, so a threshold below
// the legitimate gap caps achievable velocity at K times the threshold — the
// arm tracks slower than commanded instead of aborting.
constexpr double      kGapAbortDeg = 1.5;

// --- HOLD abort [consecutive cycles] ---
// Counts consecutive IK failures, not arm motion; resets on any good cycle.
// The servo time constant is ~15.7 ms [INFERRED from hardware, joint 7 only,
// n=3 — not a Kortex specification], about 16 cycles, so the arm needs roughly
// three time constants to settle onto a frozen target. A threshold below ~48
// would abort while the arm is still physically reacting to the hold. 64 is
// four time constants and a tolerable blind window.
//
// hold_run is logged every cycle so this reasoned figure can be replaced by an
// observed distribution.
constexpr uint32_t    kHoldAbortCycles = 64;

constexpr double kRadToDeg = 57.29577951308232;

std::atomic<bool> g_running{true};
void signal_handler(int) { g_running.store(false); }

// -----------------------------------------------------------------------------
// Angle conversions — see the convention note in the file header.
// -----------------------------------------------------------------------------

// Wrapped [0, 360) -> signed (-180, +180]. Applied to every joint on the way
// in, so the integrator and the safety filter share one convention. Continuous
// joints are included: for them the limits are sentinels and the choice is
// immaterial, and excluding them would reintroduce a per-joint branch at the
// one seam where a branch is how the bug happened.
double toSignedDeg(double a) {
    double w = std::fmod(a, 360.0);
    if (w < 0.0) w += 360.0;
    return (w > 180.0) ? w - 360.0 : w;
}

// Signed -> wrapped [0, 360), applied to every joint on the way out.
// [SPEC — Kinova support, 4 Oct 2026: always wrap the position commands before
// sending them.] The integrator's signed value is this loop's own state; the
// arm is only ever shown the wrapped equivalent.
double wrapDeg360(double a) {
    double w = std::fmod(a, 360.0);
    if (w < 0.0) w += 360.0;
    return w;
}

// Angular separation on the CIRCLE, in (-180, +180].
//
// q_send counts on the LINE — a commanded-anchor integrator accumulates without
// bound — while q_meas reports wrapped to [0, 360) [SPEC — Kinova support,
// 4 Oct 2026]. Their raw difference therefore jumps by ~360 at the seam and is
// meaningless there. Wrapping the DIFFERENCE gives the true separation on all
// seven joints through one code path, and it is invariant to which convention
// either operand is expressed in.
double wrapDiffDeg(double d) {
    d = std::fmod(d + 180.0, 360.0);
    if (d <= 0.0) d += 360.0;
    return d - 180.0;
}

// -----------------------------------------------------------------------------
// Per-cycle record — a POD, so the loop never allocates.
// -----------------------------------------------------------------------------
// Formatting strings inside a 1 kHz loop would put heap allocation into the
// cycle budget. The vector is reserved up front, push_back copies a fixed-size
// struct, and every row is formatted after the run has ended.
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
    uint32_t pos_refused_mask;   // bit j set = Site 3 zeroed joint j this cycle
    double   q_send_deg[kl::kNumJoints];
    double   q_meas_deg[kl::kNumJoints];
};

// Nearest-rank percentile. Takes its argument by value because it sorts, and
// the caller's sample order is needed again afterwards.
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
    // Three of these now match confirmed firmware behaviour rather than being
    // pessimistic guesses [SPEC — Kinova support, 4 Oct 2026]: joint limits are
    // a high-level feature and are NOT applied on the low-level path, so the
    // host carries the whole burden; continuous joints report wrapped to
    // [0, 360).
    //
    // Whether the Feedback returned by Refresh() reflects the arm before or
    // after that call's command is still unanswered, so set_feedback_pre_step
    // keeps the pessimistic reading: feedback one cycle stale. A loop correct
    // under that is correct under the other; the reverse does not hold.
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

    // Credentials are the Kinova factory defaults published in the vendor user
    // guide, not a secret: an unmodified Gen3 ships with them. A deployment
    // that changes them would source these from configuration.
    //
    // Both inactivity timeouts must be set explicitly. The SDK defaults are
    // short enough that a real session closes mid-run and the arm aborts its
    // motion with no error raised at the client.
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

    // A fault left from a previous run would reject the servoing-mode change
    // below. Failure to clear is reported but not fatal: there may have been
    // nothing to clear.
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
    //   3. enter the loop immediately  any delay faults the arm
    // Everything that can be done before step 2 is done before step 2. That
    // includes every allocation below.
    // =========================================================================
    auto feedback_init = base_cyclic->RefreshFeedback();

    // Seeding the command with the measured position makes the first packet ask
    // the arm to stay exactly where it is. Any other seed commands a step on
    // cycle zero.
    //
    // The integrator is seeded SIGNED; the command keeps the raw wrapped value
    // the arm reported. That split is the whole point of the convention note in
    // the file header.
    std::array<double, kl::kNumJoints> q0_rad{};
    k_api::BaseCyclic::Command command;
    command.set_frame_id(0);
    for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
        const double q_deg = feedback_init.actuators(static_cast<int>(i)).position();
        q0_rad[i] = toSignedDeg(q_deg) / kRadToDeg;
        command.add_actuators();
        command.mutable_actuators(static_cast<int>(i))->set_command_id(0);
        command.mutable_actuators(static_cast<int>(i))->set_position(q_deg);
    }

    // A default-constructed SafetyBounds carries the header's literal values.
    // Once the manifest exists these come from it, so simulation and hardware
    // are provably bounded by the same numbers.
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
        q_send_deg[i] = toSignedDeg(
            feedback_init.actuators(static_cast<int>(i)).position());
    }

    uint32_t hold_run = 0, hold_run_max = 0;
    uint64_t missed_deadlines = 0, hold_cycles = 0, pos_refused_cycles = 0;
    uint32_t pos_refused_any = 0;   // union of every mask seen, for the summary
    bool     aborted = false;
    std::string abort_reason;

    std::cout << "Starting " << kNumCycles << " cycles (~"
              << kNumCycles / 1000 << " s), policy period "
              << kPolicyPeriodCycles << " cycles ("
              << 1000.0 / kPolicyPeriodCycles << " Hz)\n" << std::endl;

    // --- Enter low-level servoing. The watchdog is live after this call. ---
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
            // The brackets enclose ONLY the API call. Widening them would make
            // work_dt incomparable to the ~330 us round-trip measured on
            // hardware, which is the figure the budget is argued against.
            const auto t_w0 = std::chrono::steady_clock::now();
            auto feedback = base_cyclic->Refresh(command);
            const auto t_w1 = std::chrono::steady_clock::now();
            s.work_dt_us = std::chrono::duration<double, std::micro>(t_w1 - t_w0).count();

            // ---- 2. Observation: measured positions, wrapped -> signed -> rad
            // The signed conversion happens here, once, for the same reason the
            // deg->rad conversion does: one site, one convention downstream.
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                q_meas_deg[i] = toSignedDeg(
                    feedback.actuators(static_cast<int>(i)).position());
                q_meas_rad[i] = q_meas_deg[i] / kRadToDeg;
            }

            // ---- 3. Action, held across the policy period ----
            const kl::Action action = holder.value(cycle);

            // ---- 4. The chain. Radians in, radians out. ----
            // No force sensor is on this path yet. The reflex is a pass-through
            // in this build and ignores the measurement. When the real sensor is
            // wired in here it arrives already sign-corrected — positive means
            // pressing into the surface — so the chain below carries exactly
            // one sign convention.
            constexpr double kNoContactN = 0.0;
            const kl::CycleResult r =
                cycle_chain.step(q_meas_rad, action, kNoContactN, kDtS);

            // ---- 5. HOLD branch — a per-cycle branch, never a latching state.
            // A latching state would be a second thing the loop can be in, and
            // the contact-phase encoding assumes exactly one phase variable.
            // The counter is not a state: it is an observation about how many
            // consecutive cycles have failed.
            const bool j_non_finite = std::isnan(r.w);
            if (!r.ik_ok || j_non_finite) {
                // Nothing valid to send. The previous target is re-sent, so the
                // arm's reference stops advancing and the arm stops with it.
                // q_send_deg is left exactly as it was — one half of the hold
                // invariant described in the file header.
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
                // ---- 6. The single rad -> deg site in the whole loop ----
                for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                    q_send_deg[i] = r.q_send[i] * kRadToDeg;
                }
            }

            // ---- 6b. Record which joints Site 3 refused this cycle ----
            // A refusal is not a failure and does not hold the loop — the other
            // joints keep moving. It is logged because an unlogged refusal is
            // invisible: the joint simply stops and nothing says why.
            s.pos_refused_mask = cycle_chain.lastPosRefusedMask();
            if (s.pos_refused_mask != 0u) {
                ++pos_refused_cycles;
                pos_refused_any |= s.pos_refused_mask;
            }

            // ---- 7. Gap test, in degrees, reusing the array just built ----
            // Compares on the circle — see wrapDiffDeg. Correct whichever
            // convention either operand happens to be in.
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
            // Every joint is wrapped, not only the continuous ones: q_send_deg
            // is signed, and the arm expects [0, 360) [SPEC — Kinova support,
            // 4 Oct 2026].
            //
            // The one-cycle pipeline is deliberate — the command is assembled
            // after this cycle's feedback has been used, and the transport call
            // at the top of the next cycle puts it on the wire.
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                command.mutable_actuators(static_cast<int>(i))
                       ->set_position(wrapDeg360(q_send_deg[i]));
            }
            // The arm uses frame_id and per-actuator command_id to recognise a
            // stale or duplicated packet, so both advance every cycle.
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
        // deadline — not a cycle_dt that looked large. The two differ, and only
        // the former is the quantity this run claims is near zero.
        t_next += std::chrono::microseconds(static_cast<int64_t>(kLoopPeriodUs));
        if (t_end > t_next) {
            ++missed_deadlines;
            // Skip ahead rather than spiral. More than one period late, chasing
            // every missed slot would queue a burst of zero-sleep cycles and
            // make the next measurements meaningless.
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
                      << "  refused=0x" << std::hex << s.pos_refused_mask << std::dec
                      << "  work=" << s.work_dt_us << " us" << std::endl;
        }

        // Absolute-time sleep. Sleeping for a duration instead would let each
        // cycle's overrun accumulate into the next and the period would drift.
        std::this_thread::sleep_until(t_next);
    }

    // =========================================================================
    // Shutdown
    // =========================================================================
    // Leaving low-level servoing stops the firmware watchdog. Attempted even
    // after an abort, so the arm is not left in a mode the next run must clear.
    servoing_mode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    try { base->SetServoingMode(servoing_mode); }
    catch (std::exception& e) { std::cerr << "SetServoingMode: " << e.what() << std::endl; }

    // Cycle 0 has no predecessor, so its cycle_dt is not a measurement and is
    // excluded. Non-finite manipulability means it could not be computed, which
    // is not a value and would corrupt the distribution.
    std::vector<double> cyc, work, e2e, wman;
    cyc.reserve(samples.size()); work.reserve(samples.size());
    e2e.reserve(samples.size()); wman.reserve(samples.size());
    for (size_t i = 0; i < samples.size(); ++i) {
        if (i > 0) cyc.push_back(samples[i].cycle_dt_us);
        work.push_back(samples[i].work_dt_us);
        e2e.push_back(samples[i].e2e_us);
        if (std::isfinite(samples[i].w_manip)) wman.push_back(samples[i].w_manip);
    }

    std::cout << "\n========== RUN SUMMARY ==========\n"
              << "  Cycles run:            " << samples.size() << "\n"
              << "  Missed deadlines:      " << missed_deadlines << "\n"
              << "  HOLD cycles:           " << hold_cycles << "\n"
              << "  Longest HOLD run:      " << hold_run_max
              << "  (abort threshold " << kHoldAbortCycles << ")\n"
              << "  Pos-refused cycles:    " << pos_refused_cycles
              << "  (joints mask 0x" << std::hex << pos_refused_any << std::dec << ")\n"
              << "  Aborted:               " << (aborted ? abort_reason : "no") << "\n"
              << "  work_dt  p50 / p99.9:  " << percentile(work, 0.50)
              << " / " << percentile(work, 0.999) << " us\n"
              << "  e2e      p50 / p99.9:  " << percentile(e2e, 0.50)
              << " / " << percentile(e2e, 0.999) << " us\n"
              << "  cycle_dt p50 / p99.9:  " << percentile(cyc, 0.50)
              << " / " << percentile(cyc, 0.999) << " us\n"
              << "  w        min / p50:    " << (wman.empty() ? 0.0 : percentile(wman, 0.0))
              << " / " << (wman.empty() ? 0.0 : percentile(wman, 0.50)) << "\n"
              << "=================================\n";

    // Rows are formatted here, after the timed section, for the reason given
    // with the Sample struct. The scope closes the logger, which flushes it.
    {
        std::string header =
            "cycle,cycle_dt_us,work_dt_us,e2e_us,f_des,vx,vy,wx,wy,wz,"
            "w_manip,max_gap_deg,hold_run,hold_reason,pos_refused_mask";
        for (uint32_t i = 0; i < kl::kNumJoints; ++i) header += ",q_send_deg" + std::to_string(i);
        for (uint32_t i = 0; i < kl::kNumJoints; ++i) header += ",q_meas_deg" + std::to_string(i);

        kl::CsvLogger log("step1_loop.csv", header);
        log.reserve(samples.size());
        char buf[768];
        for (size_t i = 0; i < samples.size(); ++i) {
            const Sample& s = samples[i];
            int n = std::snprintf(buf, sizeof(buf),
                "%zu,%.1f,%.1f,%.1f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.9f,%.6f,%u,%u,%u",
                i, s.cycle_dt_us, s.work_dt_us, s.e2e_us,
                s.f_des, s.vx, s.vy, s.wx, s.wy, s.wz,
                s.w_manip, s.max_gap_deg, s.hold_run,
                static_cast<unsigned>(s.hold_reason),
                static_cast<unsigned>(s.pos_refused_mask));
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
