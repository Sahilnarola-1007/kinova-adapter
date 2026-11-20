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
//          the GAP test, the HOLD branch and its counter, CSV assembly,
//          and the read of the measured force from the ForceMailbox.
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
// Run:    ./step1_loop [free|hold|wipe]   (no chrt / taskset: see THREADS below)
//
// RUN MODES. The action source is chosen on the command line:
//   free  ScriptedSource: small mean-zero motion in free space, f_des = 0.
//         The 7 Oct timing runs. The default.
//   hold  SurfaceTaskSource: approach, press at 5 N, hold, unload.
//   wipe  As hold, plus three out-and-back strokes along task x.
// In hold and wipe every phase after the approach is timed from the first
// cycle the controller reports contact; this loop passes that moment to the
// source with onContact().
// In hold and wipe the five tangential channels are zeroed whenever the
// controller is not in contact, so the tool never slides through free space.
//
// TASK FRAME. Set once, before the loop, from the TARGET's pose: here a taught
// horizontal surface (kSurfaceFrame), task +z pointing down into it. It does
// not follow the tool, so a tool held a few degrees off vertical still
// approaches straight down and wipes parallel to the surface.
//
// THREADS. A thread copies its creator's scheduling policy, priority and CPU
// affinity at creation, so the ORDER in main() decides which threads are
// real-time:
//   1. ForceSubscriber is constructed first: the ROS helper thread and the
//      DDS threads are created at normal priority and stay there.
//   2. main() raises itself to SCHED_FIFO 80, pinned to CPU 2.
//   3. Every thread created after the raise inherits SCHED_FIFO 80 on CPU 2.
//      On hardware that includes four Kortex SDK worker threads, started
//      while the transports and sessions are set up (the mock build has
//      none). Every recorded hardware timing was measured in this
//      configuration.
// Running the whole process under chrt/taskset would make the ROS threads
// real-time too, which is exactly what this ordering avoids.
//
// FORCE. The loop reads the newest /wrench_raw sample from the mailbox every
// cycle and logs it raw with its age. In hold and wipe the GravityCompensator
// removes the tool's weight and the stored bias from the raw wrench, at the
// measured pose, and the corrected tool-frame force is what step() receives.
// The projection onto the task normal and the single sign flip happen inside
// step(); neither this file nor the compensator changes the sign. Until the
// first sample arrives, whenever the newest sample is older than
// kForceMaxAgeUs, and whenever the compensator refuses, the vector passed is
// NaN, which step() treats as "no force information": vz stays zero. The raw
// sample is still logged, with f_used = 0 when it was too old. Free mode does
// not tare, so it always passes NaN; its f_des is zero, so vz is zero either
// way.
//
// TARE. The sensor node biases the sensor (BIAS_SET) in free space at the
// start pose before this program runs, which zeroes the reading WITH the
// tool's weight on it. In hold and wipe, before entering low-level servoing,
// the compensator tares over every sample of a kTareCheckMs window at the
// measured start pose. The stored force bias is then minus the tool weight at
// that pose, so its magnitude must equal mass * g; the program refuses to
// start if the two differ by more than kTareMaxN. Mass and CoG come from
// --tool-mass and --tool-cog, required in hold and wipe. The tare values are
// written to step1_loop_meta.txt beside the CSV.
//
// MOCK. The mock build seeds the arm at kMockStartPoseDeg and replaces the
// sensor with a MockSurface kMockSurfaceGapM below the start tip, so hold and
// wipe run end to end without hardware. In hold and wipe the mock reading also
// carries the tool's weight as a biased sensor would, G(q_true) - G(q_start),
// and the mock tares and runs the start check exactly as the hardware build.
// =============================================================================

#include "kinova_lowlevel/ActionSource.hpp"
#include "kinova_lowlevel/ControlCycle.hpp"
#include "kinova_lowlevel/CsvLogger.hpp"
#include "kinova_lowlevel/ForceGate.hpp"
#include "kinova_lowlevel/ForceMailbox.hpp"
#include "kinova_lowlevel/ForceSubscriber.hpp"
#include "kinova_lowlevel/GravityCompensator.hpp"
#include "kinova_lowlevel/LoopConstants.hpp"
#include "kinova_lowlevel/SurfaceTaskSource.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <pthread.h>
#include <sched.h>

#ifdef USE_KORTEX_MOCK
#include "kinova_lowlevel/MockSurface.hpp"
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

// Loop period, policy period and the GAP / HOLD abort thresholds are shared
// with the simulation runner; values and their derivations in LoopConstants.hpp.
using kl::kLoopPeriodUs;
using kl::kDtS;
using kl::kPolicyPeriodCycles;
using kl::kGapAbortDeg;
using kl::kHoldAbortCycles;

constexpr uint64_t    kNumCycles    = 60000;  // 60 s at 1 kHz

constexpr double kRadToDeg = 57.29577951308232;

// --- Real-time placement of the loop thread ---
// The values the 5 and 7 Oct hardware runs used, previously set with
// chrt -f 80 taskset -c 2.
constexpr int kRtPriority = 80;
constexpr int kRtCpu      = 2;

// --- Force path ---
// The sensor node publishes at 500 Hz by default (publish_rate_hz in
// mae_sensor_node.py), one sample every 2 ms. 20 ms is ten publish periods:
// long enough not to fire on scheduling jitter in the Python publisher, short
// enough that a frozen reading cannot press for long. At the 2 mm/s approach
// speed, 20 ms is 40 um of travel.
constexpr int64_t kForceMaxAgeNs = 20'000'000;

// Tare and start check before the loop (hold and wipe).
// The stored force bias must match the tool weight to within the contact-off
// threshold (0.5 N, ControlCycle); a larger mismatch is a contact during the
// bias or the tare, or a wrong mass, and the switch could read it as contact.
constexpr double kTareMaxN          = 0.5;    // [N]
constexpr int    kTareCheckMs       = 200;    // [ms] tare averaging window
constexpr int    kFirstSampleWaitMs = 2000;   // [ms] no sample by then = sensor not running

// Task frame: a taught horizontal surface. Columns are task x, y, z in base
// axes. Task z = base -z (into the surface), task x = base +x (the wipe
// direction), task y = z cross x = base -y. A proper rotation (det +1).
Eigen::Matrix3d surfaceFrame() {
    Eigen::Matrix3d R;
    R << 1.0,  0.0,  0.0,
         0.0, -1.0,  0.0,
         0.0,  0.0, -1.0;
    return R;
}

#ifdef USE_KORTEX_MOCK
// Tool-down pose read from the arm on 19 Oct 2026 [MEASURED, Web App], in the
// signed convention. Kortex reported 357.24, 27.05, 179.26, 265.08, 1.03,
// 305.93, 85.99 deg.
constexpr std::array<double, 7> kMockStartPoseDeg = {
    -2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99};
constexpr double kMockSurfaceGapM      = 0.010;   // [m] start tip to surface
constexpr double kMockSurfaceStiffness = 5.0e3;   // [N/m] as in test_contact_mock #7
#endif

enum class RunMode { kFree, kHold, kWipe };

const char* modeName(RunMode m) {
    switch (m) {
        case RunMode::kFree: return "free";
        case RunMode::kHold: return "hold";
        case RunMode::kWipe: return "wipe";
    }
    return "?";
}

// Tool payload from the command line: mass [kg] and centre of gravity [m] in
// the tool frame of computeFK, measured from ft_site, the point the sensor
// reports torque about.
struct ToolArgs {
    std::optional<double>          mass_kg;
    std::optional<Eigen::Vector3d> cog_m;
};

// Parses one number, refusing trailing characters and non-finite values.
bool parseNumber(const char* s, double& v) {
    char* end = nullptr;
    v = std::strtod(s, &end);
    return end != s && *end == '\0' && std::isfinite(v);
}

// Reads the mode and the tool payload from the command line. ROS arguments are
// ignored. Returns false on an argument it does not recognise or a malformed
// number. Whether the payload is required depends on the mode; main() checks.
bool parseArgs(int argc, char** argv, RunMode& mode, ToolArgs& tool) {
    mode = RunMode::kFree;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--ros-args") break;
        if      (a == "free") mode = RunMode::kFree;
        else if (a == "hold") mode = RunMode::kHold;
        else if (a == "wipe") mode = RunMode::kWipe;
        else if (a == "--tool-mass") {
            double m = 0.0;
            if (i + 1 >= argc || !parseNumber(argv[i + 1], m)) return false;
            tool.mass_kg = m;
            i += 1;
        } else if (a == "--tool-cog") {
            Eigen::Vector3d c;
            if (i + 3 >= argc) return false;
            for (int k = 0; k < 3; ++k) {
                if (!parseNumber(argv[i + 1 + k], c[k])) return false;
            }
            tool.cog_m = c;
            i += 3;
        }
        else return false;
    }
    return true;
}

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

// Raises the CALLING thread to SCHED_FIFO at `priority`, pinned to `cpu`.
// Threads that already exist are not affected; threads created by this thread
// afterwards inherit the same policy, priority and CPU. Returns false and
// prints the reason if the OS refuses (usually missing real-time permission).
bool raiseToRealtime(int priority, int cpu) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (rc != 0) {
        std::cerr << "pthread_setaffinity_np(cpu " << cpu << ") failed: "
                  << std::strerror(rc) << std::endl;
        return false;
    }
    sched_param param{};
    param.sched_priority = priority;
    rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    if (rc != 0) {
        std::cerr << "pthread_setschedparam(SCHED_FIFO " << priority << ") failed: "
                  << std::strerror(rc) << std::endl;
        return false;
    }
    return true;
}

int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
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
    // Measured force as published on /wrench_raw [N], raw sensor sign.
    // NaN until the first sample arrives.
    double   f_meas_x, f_meas_y, f_meas_z;
    double   f_age_us;       // loop read time minus host receive time
    uint64_t f_count;        // mailbox write count; repeats mean no new sample
    uint8_t  f_fresh;        // 1 if a new sample arrived since the last cycle
    // What step() made of the force: the task-normal component (positive =
    // pressing), the contact state, and the vz the switch chose.
    double   f_n;
    uint8_t  in_contact;
    double   vz;
    uint8_t  f_used;         // 1 if the sample was fresh enough to pass to step()
    // The wrench with the tool's weight and the bias removed [N, N*m], tool
    // frame; its force part is what step() received. NaN whenever step()
    // received NaN.
    double   f_corr[6];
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

kl::Wrench6 toWrench(const kl::ForceSample& s) {
    kl::Wrench6 w;
    w << s.fx, s.fy, s.fz, s.tx, s.ty, s.tz;
    return w;
}

#ifndef USE_KORTEX_MOCK
// Every new sample received over kTareCheckMs, with the arm still. Runs before
// low-level servoing, so sleeping here costs nothing. Returns false, with the
// reason, if no sample arrives.
bool collectTareWindow(kl::ForceMailbox& mailbox, std::vector<kl::Wrench6>& window,
                       std::string& why) {
    kl::ForceSample s{};
    const auto t_give_up = std::chrono::steady_clock::now()
                         + std::chrono::milliseconds(kFirstSampleWaitMs);
    while (!mailbox.read(s)) {
        if (std::chrono::steady_clock::now() > t_give_up) {
            why = "no force sample within " + std::to_string(kFirstSampleWaitMs)
                + " ms: is the sensor node active and publishing /wrench_raw?";
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    uint64_t last_count = 0;
    const auto t_end = std::chrono::steady_clock::now()
                     + std::chrono::milliseconds(kTareCheckMs);
    while (std::chrono::steady_clock::now() < t_end) {
        if (mailbox.read(s) && s.count != last_count) {
            last_count = s.count;
            window.push_back(toWrench(s));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (window.empty()) {
        why = "the force stream stopped during the tare";
        return false;
    }
    return true;
}
#endif

// What the start check compared, kept for the printout and the meta file.
struct StartCheck {
    double bias_f_norm = 0.0;   // [N] |force part of the stored bias|
    double weight_n    = 0.0;   // [N] mass * g
    double diff_n      = 0.0;   // [N] bias_f_norm - weight_n
};

// Tares at q and checks the stored force bias against the tool weight. The
// sensor was biased at the start pose with the tool on it, so the bias is
// -G(q) and its magnitude must equal mass * g. The compensated reading is not
// checked: it is zero by construction right after the tare.
bool tareAndCheck(kl::GravityCompensator& gravity, const std::vector<kl::Wrench6>& window,
                  const std::array<double, kl::kNumJoints>& q, StartCheck& c,
                  std::string& why) {
    if (!gravity.tareAt(window, q)) {
        why = "the tare refused a non-finite sample or pose";
        return false;
    }
    c.bias_f_norm = gravity.bias().head<3>().norm();
    c.weight_n    = gravity.mass() * gravity.g();
    c.diff_n      = c.bias_f_norm - c.weight_n;
    if (std::fabs(c.diff_n) > kTareMaxN) {
        why = "|bias force| " + std::to_string(c.bias_f_norm) + " N differs from mass*g "
            + std::to_string(c.weight_n) + " N by " + std::to_string(c.diff_n)
            + " N (limit " + std::to_string(kTareMaxN) + " N): re-bias at this pose,"
              " tool clear of everything, cable slack; check --tool-mass";
        return false;
    }
    return true;
}

// step1_loop_meta.txt: the payload and tare of this run, key = value.
void writeMeta(const kl::GravityCompensator& gravity, const Eigen::Vector3d& cog,
               const StartCheck& c) {
    std::ofstream f("step1_loop_meta.txt");
    if (!f) {
        std::cerr << "Warning: failed to open step1_loop_meta.txt" << std::endl;
        return;
    }
    char buf[256];
    std::snprintf(buf, sizeof(buf), "mass_kg = %.17g\n", gravity.mass());
    f << buf;
    std::snprintf(buf, sizeof(buf), "cog_m = %.17g %.17g %.17g\n", cog.x(), cog.y(), cog.z());
    f << buf;
    std::snprintf(buf, sizeof(buf), "g_m_s2 = %.17g\n", gravity.g());
    f << buf;
    const kl::Wrench6& b = gravity.bias();
    std::snprintf(buf, sizeof(buf), "bias_N_Nm = %.17g %.17g %.17g %.17g %.17g %.17g\n",
                  b(0), b(1), b(2), b(3), b(4), b(5));
    f << buf;
    std::snprintf(buf, sizeof(buf), "mass_g_N = %.17g\n", c.weight_n);
    f << buf;
    std::snprintf(buf, sizeof(buf), "start_check_diff_N = %.17g\n", c.diff_n);
    f << buf;
}

void printStartCheck(const StartCheck& c) {
    std::cout << "Start check: |bias_F| = " << c.bias_f_norm << " N, mass*g = "
              << c.weight_n << " N, difference = " << c.diff_n << " N (limit "
              << kTareMaxN << " N)\n";
}

}  // namespace

// =============================================================================
int main(int argc, char** argv) {
    RunMode  mode{};
    ToolArgs tool;
    if (!parseArgs(argc, argv, mode, tool)) {
        std::cerr << "usage: step1_loop [free|hold|wipe]"
                     " [--tool-mass <kg> --tool-cog <x> <y> <z>]" << std::endl;
        return 2;
    }

    // Hold and wipe remove the tool's weight from the force, so they need the
    // payload. Free mode does not tare and passes no force to step().
    std::optional<kl::GravityCompensator> gravity;
    if (mode != RunMode::kFree) {
        if (!tool.mass_kg || !tool.cog_m) {
            std::cerr << "Refusing to start: " << modeName(mode) << " needs --tool-mass <kg>"
                         " and --tool-cog <x> <y> <z> (m, tool frame, about ft_site)"
                      << std::endl;
            return 2;
        }
        try {
            gravity.emplace(*tool.mass_kg, *tool.cog_m);
        } catch (const std::invalid_argument& e) {
            std::cerr << "Refusing to start: " << e.what() << std::endl;
            return 2;
        }
        std::cout << "Tool payload: mass " << gravity->mass() << " kg, CoG ("
                  << tool.cog_m->x() << ", " << tool.cog_m->y() << ", " << tool.cog_m->z()
                  << ") m, g " << gravity->g() << " m/s^2\n";
    }

    // =========================================================================
    // Force path first, while this thread still has normal priority, so the
    // helper thread inherits normal priority. See THREADS in the file header.
    // =========================================================================
    kl::RclcppGuard     ros_guard(argc, argv);
    kl::ForceMailbox    force_mailbox;
    kl::ForceSubscriber force_subscriber(force_mailbox);

    // Installed after rclcpp::init so ROS cannot replace it.
    std::signal(SIGINT, signal_handler);

    // This thread, and every thread it creates from here on, becomes
    // real-time (see THREADS in the file header). Refused permission is fatal
    // on the arm, where the measured timing depends on it; the mock continues
    // so the build stays runnable on any machine.
    if (!raiseToRealtime(kRtPriority, kRtCpu)) {
#ifdef USE_KORTEX_MOCK
        std::cerr << "Warning: continuing without real-time priority (mock)." << std::endl;
#else
        std::cerr << "Real-time priority is required on hardware. Aborting." << std::endl;
        return 1;
#endif
    }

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
    // One mock step per Refresh(), as in test_contact_mock.
    k_api::mock_control::set_fixed_dt(kDtS);
    for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
        k_api::mock_control::seed_position(i, kMockStartPoseDeg[i]);
    }
    std::cout << "step1_loop: MOCK build, mode " << modeName(mode) << "\n";
#else
    std::cout << "step1_loop: HARDWARE build, mode " << modeName(mode) << "\n";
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

    // Used by both tare sites when the start is refused.
    auto close_connection = [&]() {
        session_tcp->CloseSession();
        session_udp->CloseSession();
        router_tcp->SetActivationStatus(false);
        router_udp->SetActivationStatus(false);
        transport_tcp->disconnect();
        transport_udp->disconnect();
    };

#ifndef USE_KORTEX_MOCK
    // Tare and start check, before the watchdog exists. Uses its own feedback
    // read, so the seeding sequence below is unchanged.
    if (gravity) {
        const auto fb = base_cyclic->RefreshFeedback();
        std::array<double, kl::kNumJoints> q_check{};
        for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
            q_check[i] = toSignedDeg(fb.actuators(static_cast<int>(i)).position()) / kRadToDeg;
        }

        std::vector<kl::Wrench6> window;
        StartCheck check;
        std::string why;
        const bool ok = collectTareWindow(force_mailbox, window, why)
                     && tareAndCheck(*gravity, window, q_check, check, why);
        if (gravity->tared()) {
            std::cout << "Tare: " << window.size() << " samples over " << kTareCheckMs << " ms\n";
            printStartCheck(check);
            writeMeta(*gravity, *tool.cog_m, check);
        }
        if (!ok) {
            std::cerr << "Refusing to start: " << why << std::endl;
            close_connection();
            return 1;
        }
    }
#endif

    // =========================================================================
    // Mandatory startup order — the firmware watchdog is not user-configurable.
    // (The force path and the real-time raise already happened at the top.)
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
    cycle_chain.setTaskFrame(surfaceFrame());

    kl::ScriptedSource      scripted;
    kl::SurfaceTaskSource   surface_task(kl::SurfaceTaskProfile{}, mode == RunMode::kWipe);
    const kl::ActionSource& source = (mode == RunMode::kFree)
        ? static_cast<const kl::ActionSource&>(scripted)
        : static_cast<const kl::ActionSource&>(surface_task);
    kl::ActionHolder    holder(source, kPolicyPeriodCycles, kDtS);

    {
        const Eigen::Matrix3d& R = cycle_chain.taskFrame();
        std::cout << "Task frame (columns = task x, y, z in base axes):\n"
                  << "  [" << R(0, 0) << " " << R(0, 1) << " " << R(0, 2) << "]\n"
                  << "  [" << R(1, 0) << " " << R(1, 1) << " " << R(1, 2) << "]\n"
                  << "  [" << R(2, 0) << " " << R(2, 1) << " " << R(2, 2) << "]\n";
    }

#ifdef USE_KORTEX_MOCK
    // A spring surface below the start tip stands in for the table and the sensor.
    const KinovaKinematics mock_kin;
    const double start_tip_z = mock_kin.getPosition(mock_kin.computeFK(q0_rad)).z();
    const kl::MockSurface mock_surface(start_tip_z - kMockSurfaceGapM, kMockSurfaceStiffness);
    std::array<double, kl::kNumJoints> q_true_rad{};
    std::cout << "Mock surface at z = " << mock_surface.surfaceZ() << " m, "
              << kMockSurfaceGapM * 1e3 << " mm below the start tip\n";

    // The mock sensor is biased at the true start pose, as the sensor node does
    // on hardware: it reads G(q_true) - G(q_start) on top of the contact force.
    // The surface is frictionless and pushes at the tip, and reports no torque.
    for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
        q_true_rad[i] = k_api::mock_control::true_position(i) / kRadToDeg;
    }
    auto rotationAt = [&](const std::array<double, kl::kNumJoints>& q) -> Eigen::Matrix3d {
        return mock_kin.getRotation(mock_kin.computeFK(q));
    };
    const kl::Wrench6 g_at_bias = gravity ? gravity->gravityWrench(rotationAt(q_true_rad))
                                          : kl::Wrench6::Zero();
    auto mockReading = [&](const std::array<double, kl::kNumJoints>& q_true) -> kl::Wrench6 {
        kl::Wrench6 w = kl::Wrench6::Zero();
        w.head<3>() = mock_surface.forceTool(q_true);
        if (gravity) w -= g_at_bias - gravity->gravityWrench(rotationAt(q_true));
        return w;
    };

    // Tare and start check, as on hardware: a kTareCheckMs window at one
    // sample per loop period, the arm still at the start pose.
    if (gravity) {
        const auto n_window = static_cast<size_t>(kTareCheckMs * 1000.0 / kLoopPeriodUs);
        const std::vector<kl::Wrench6> window(n_window, mockReading(q_true_rad));
        StartCheck check;
        std::string why;
        const bool ok = tareAndCheck(*gravity, window, q0_rad, check, why);
        if (gravity->tared()) {
            std::cout << "Tare: " << window.size() << " samples over " << kTareCheckMs << " ms\n";
            printStartCheck(check);
            writeMeta(*gravity, *tool.cog_m, check);
        }
        if (!ok) {
            std::cerr << "Refusing to start: " << why << std::endl;
            close_connection();
            return 1;
        }
    }
#endif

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
    uint64_t force_fresh_cycles = 0;
    uint64_t force_last_count   = 0;
    kl::ForceSample force{};        // last good sample, kept when a read fails
    bool     force_valid = false;
    uint64_t force_stale_cycles = 0;   // a sample existed but was too old to use
    bool     overloaded = false;       // latched: measured force passed kForceOverloadN
    uint64_t overload_cycle = 0;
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
            kl::Action action = holder.value(cycle);
            if (mode != RunMode::kFree) {
                // No sliding through free space: tangential motion only while
                // touching. Uses last cycle's contact state, the newest known.
                kl::gateTangentialChannels(action, cycle_chain.inContact());
                if (overloaded) action.f_des = 0.0;
            }

            // ---- 4a. Measured force, newest sample. Never blocks. ----
            // A failed read keeps the previous sample; f_count then repeats.
#ifdef USE_KORTEX_MOCK
            // The surface reacts to where the arm really is, and reports in the
            // TRUE tool frame, as a wrist sensor would.
            for (uint32_t i = 0; i < kl::kNumJoints; ++i) {
                q_true_rad[i] = k_api::mock_control::true_position(i) / kRadToDeg;
            }
            const kl::Wrench6 w_mock = mockReading(q_true_rad);
            const int64_t t_read_ns = steadyNowNs();
            force.fx = w_mock(0);
            force.fy = w_mock(1);
            force.fz = w_mock(2);
            force.tx = w_mock(3);
            force.ty = w_mock(4);
            force.tz = w_mock(5);
            force.t_rx_ns = t_read_ns;
            ++force.count;
            force_valid = true;
#else
            if (force_mailbox.read(force)) force_valid = true;
            const int64_t t_read_ns = steadyNowNs();
#endif
            constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
            s.f_meas_x = force_valid ? force.fx : kNaN;
            s.f_meas_y = force_valid ? force.fy : kNaN;
            s.f_meas_z = force_valid ? force.fz : kNaN;
            s.f_age_us = force_valid ? (t_read_ns - force.t_rx_ns) * 1e-3 : kNaN;
            s.f_count  = force.count;
            s.f_fresh  = (force.count != force_last_count) ? 1u : 0u;
            if (s.f_fresh) ++force_fresh_cycles;
            force_last_count = force.count;

            // ---- 4b. Stale-force guard ----
            // Too old, or none yet: pass NaN, which holds vz at zero.
            const bool f_used = kl::forceSampleUsable(
                force_valid, force.t_rx_ns, t_read_ns, kForceMaxAgeNs);
            if (force_valid && !f_used) ++force_stale_cycles;
            s.f_used = f_used ? 1u : 0u;

            // ---- 4c. Gravity and bias removed, at the measured pose ----
            // Free mode has no compensator, and a refusal leaves `corrected`
            // NaN: either way step() receives NaN, as for a missing sample.
            kl::Wrench6 corrected = kl::Wrench6::Constant(kNaN);
            if (f_used && gravity) {
                gravity->compensateAt(toWrench(force), q_meas_rad, corrected);
            }
            for (int k = 0; k < 6; ++k) s.f_corr[k] = corrected(k);

            // ---- 4d. The chain. Radians in, radians out. ----
            // The corrected force goes in, in tool axes, raw sign.
            const Eigen::Vector3d f_tool = corrected.head<3>();
            const kl::CycleResult r =
                cycle_chain.step(q_meas_rad, action, f_tool, kDtS);
            s.f_n        = r.f_n;
            s.in_contact = r.in_contact ? 1u : 0u;
            s.vz         = r.vz;

            // ---- 4e. Overload: unload for the rest of the run ----
            if (!overloaded && std::isfinite(r.f_n) && kl::overloadTripped(r.f_n)) {
                overloaded = true;
                overload_cycle = cycle;
            }

            // ---- 4f. First contact starts the task clock (hold / wipe) ----
            if (r.in_contact) surface_task.onContact(static_cast<double>(cycle) * kDtS);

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
    std::vector<double> cyc, work, e2e, wman, fage, fn_contact;
    cyc.reserve(samples.size()); work.reserve(samples.size());
    e2e.reserve(samples.size()); wman.reserve(samples.size());
    fage.reserve(samples.size()); fn_contact.reserve(samples.size());
    for (size_t i = 0; i < samples.size(); ++i) {
        if (i > 0) cyc.push_back(samples[i].cycle_dt_us);
        work.push_back(samples[i].work_dt_us);
        e2e.push_back(samples[i].e2e_us);
        if (std::isfinite(samples[i].w_manip)) wman.push_back(samples[i].w_manip);
        if (std::isfinite(samples[i].f_age_us)) fage.push_back(samples[i].f_age_us);
        if (samples[i].in_contact && std::isfinite(samples[i].f_n)) {
            fn_contact.push_back(samples[i].f_n);
        }
    }
    const InterventionCounter& iv = cycle_chain.interventions();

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
              << "  Force samples recv:    " << force.count << "\n"
              << "  Cycles with new force: " << force_fresh_cycles
              << " of " << samples.size() << "\n"
              << "  force age p50 / p99.9: "
              << (fage.empty() ? 0.0 : percentile(fage, 0.50)) << " / "
              << (fage.empty() ? 0.0 : percentile(fage, 0.999)) << " us\n"
              << "  Stale-force cycles:    " << force_stale_cycles
              << "  (limit " << kForceMaxAgeNs / 1000 << " us)\n"
              << "  Mode:                  " << modeName(mode) << "\n"
              << "  Cycles in contact:     " << fn_contact.size() << "\n"
              << "  f_n in contact min / p50 / max: "
              << (fn_contact.empty() ? 0.0 : percentile(fn_contact, 0.0)) << " / "
              << (fn_contact.empty() ? 0.0 : percentile(fn_contact, 0.50)) << " / "
              << (fn_contact.empty() ? 0.0 : percentile(fn_contact, 1.0)) << " N\n"
              << "  Overload unload:       "
              << (overloaded ? "YES at cycle " + std::to_string(overload_cycle) : std::string("no"))
              << "\n"
              << "  Interventions:         force " << iv.force_scaled
              << ", v_tan " << iv.v_tan_scaled << ", omega " << iv.omega_scaled
              << ", workspace " << iv.workspace_refused
              << ", joint vel " << iv.joint_vel_scaled
              << ", joint pos " << iv.joint_pos_refused
              << ", non-finite " << iv.non_finite_rejected << "\n"
              << "=================================\n";

    // Rows are formatted here, after the timed section, for the reason given
    // with the Sample struct. The scope closes the logger, which flushes it.
    {
        std::string header =
            "cycle,cycle_dt_us,work_dt_us,e2e_us,f_des,vx,vy,wx,wy,wz,"
            "w_manip,max_gap_deg,hold_run,hold_reason,pos_refused_mask";
        for (uint32_t i = 0; i < kl::kNumJoints; ++i) header += ",q_send_deg" + std::to_string(i);
        for (uint32_t i = 0; i < kl::kNumJoints; ++i) header += ",q_meas_deg" + std::to_string(i);
        // Appended last so the existing column indices are unchanged.
        header += ",f_meas_x,f_meas_y,f_meas_z,f_age_us,f_count,f_fresh";
        header += ",f_n,in_contact,vz";
        header += ",f_used";
        header += ",f_corr_x,f_corr_y,f_corr_z,t_corr_x,t_corr_y,t_corr_z";

        kl::CsvLogger log("step1_loop.csv", header);
        log.reserve(samples.size());
        char buf[1024];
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
            n += std::snprintf(buf + n, sizeof(buf) - static_cast<size_t>(n),
                ",%.6f,%.6f,%.6f,%.1f,%llu,%u",
                s.f_meas_x, s.f_meas_y, s.f_meas_z, s.f_age_us,
                static_cast<unsigned long long>(s.f_count),
                static_cast<unsigned>(s.f_fresh));
            n += std::snprintf(buf + n, sizeof(buf) - static_cast<size_t>(n),
                ",%.6f,%u,%.6f,%u",
                s.f_n, static_cast<unsigned>(s.in_contact), s.vz,
                static_cast<unsigned>(s.f_used));
            for (int k = 0; k < 6; ++k)
                n += std::snprintf(buf + n, sizeof(buf) - static_cast<size_t>(n), ",%.6f", s.f_corr[k]);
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
