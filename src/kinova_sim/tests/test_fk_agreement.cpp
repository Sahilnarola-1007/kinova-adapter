// =============================================================================
// test_fk_agreement — MuJoCo pinch_site vs KinovaKinematics::computeFK
// =============================================================================
// Two independent kinematic chains for the same arm must agree:
//   · MuJoCo: body pos/quat tree from gen3.xml, read at site "pinch_site".
//   · computeFK: the classical DH table in KinovaKinematics.cpp, tool_offset 0.
//
// They are comparable because both are expressed in the same frame: base_link is
// a direct child of <worldbody> with no pos, no quat and no joint, so the MuJoCo
// world frame IS the arm's base frame (verified 25 Oct 2026). And pinch_site
// coincides with Kinova's interface module frame (User Guide Table 94 row
// "7 (to interface)", Figure 84), which is the tool-mounting face computeFK
// reports at tool_offset_z = 0.
//
// Nothing here compensates for a mismatch. If a pose disagrees the test fails and
// prints the numbers; the fix is never a wider gate, an edited gen3.xml or an
// edited DH table.
//
// Units: radians in, metres and degrees out. Joint values are written into qpos
// by joint NAME through jnt_qposadr, never by index.
// =============================================================================

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <kinova_kinematics/KinovaKinematics.hpp>
#include <kinova_kinematics/SafetyFilter.hpp>

#include <eigen3/Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {

constexpr int    kNumJoints = 7;
constexpr double kPi        = 3.14159265358979323846;
constexpr double kDegToRad  = kPi / 180.0;

// ── Gates ────────────────────────────────────────────────────────────────────
// Position: 1.0 mm hard. Kinova's Table 94 quotes link lengths to 0.1 mm, so a
// residual of 0.1-0.5 mm is expected from rounding alone; anything past 0.5 mm
// is printed as a WARNING because it is larger than that explanation covers.
constexpr double kPosHardMm = 1.0;
constexpr double kPosWarnMm = 0.5;

// Orientation: every rotation on both sides is an exact multiple of 90 deg, so
// the only expected residual is float rounding. 0.01 deg is far above that and
// far below any real frame error.
constexpr double kRotHardDeg = 0.01;

constexpr std::uint64_t kRandomSeed  = 20261025;
constexpr int           kRandomPoses = 200;

using Q = std::array<double, kNumJoints>;

// Geodesic angle of R_fk^T * R_mj, in degrees. Same construction as
// geodesicDeg() in kinova_wrapper/tests/hardware/test_hw_fk_ik.cpp: trace(AB) ==
// trace(BA), so the product order does not change the ANGLE, and the clamp
// guards acos against FP drift past +-1.
double geodesicDeg(const Eigen::Matrix3d& R_fk, const Eigen::Matrix3d& R_mj)
{
    const Eigen::Matrix3d R_err = R_fk.transpose() * R_mj;
    double c = (R_err.trace() - 1.0) / 2.0;
    c = std::clamp(c, -1.0, 1.0);
    return std::acos(c) * 180.0 / kPi;
}

// Wrapped [0, 360) -> signed (-180, +180]. Mirrors toSignedDeg() in
// kinova_lowlevel/src/step1_loop.cpp:291; duplicated rather than included
// because that definition is private to that translation unit.
double toSignedDeg(double a)
{
    double w = std::fmod(a, 360.0);
    if (w < 0.0) w += 360.0;
    return (w > 180.0) ? w - 360.0 : w;
}

struct ModelDeleter { void operator()(mjModel* m) const noexcept { mj_deleteModel(m); } };
struct DataDeleter  { void operator()(mjData*  d) const noexcept { mj_deleteData(d);  } };

// Owns the MuJoCo side and the name->qpos address table, so no test indexes qpos
// positionally.
class MujocoFk
{
public:
    bool load(std::string* error_out)
    {
        const std::string path =
            std::string(KINOVA_SIM_MODELS_DIR) + "/gen3/insertion_scene.xml";

        char error[1024] = "";
        model_.reset(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
        if (!model_) {
            *error_out = "mj_loadXML failed for " + path + ": " + error;
            return false;
        }
        data_.reset(mj_makeData(model_.get()));
        if (!data_) { *error_out = "mj_makeData failed"; return false; }

        for (int j = 0; j < kNumJoints; ++j) {
            const std::string name = "joint_" + std::to_string(j + 1);
            const int id = mj_name2id(model_.get(), mjOBJ_JOINT, name.c_str());
            if (id < 0) { *error_out = "joint not found: " + name; return false; }
            qpos_adr_[j] = model_->jnt_qposadr[id];
        }

        site_id_ = mj_name2id(model_.get(), mjOBJ_SITE, "pinch_site");
        if (site_id_ < 0) { *error_out = "site not found: pinch_site"; return false; }
        return true;
    }

    // Forward kinematics only: no dynamics, no contacts, no stepping.
    void poseAt(const Q& q, Eigen::Vector3d* p, Eigen::Matrix3d* R) const
    {
        for (int j = 0; j < kNumJoints; ++j) data_->qpos[qpos_adr_[j]] = q[j];
        mj_kinematics(model_.get(), data_.get());

        *p = Eigen::Map<const Eigen::Vector3d>(data_->site_xpos + 3 * site_id_);
        // site_xmat is row-major 3x3; Eigen defaults to column-major.
        *R = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
                 data_->site_xmat + 9 * site_id_);
    }

private:
    std::unique_ptr<mjModel, ModelDeleter> model_;
    std::unique_ptr<mjData,  DataDeleter>  data_;
    std::array<int, kNumJoints>            qpos_adr_{};
    int                                    site_id_ = -1;
};

// One pose's residual, kept so the group summary can name the worst offender.
struct Residual
{
    Q      q{};
    double pos_mm  = 0.0;
    double rot_deg = 0.0;
};

std::string formatQ(const Q& q)
{
    std::string s = "[";
    for (int j = 0; j < kNumJoints; ++j) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%s%.6f", (j ? ", " : ""), q[j]);
        s += buf;
    }
    return s + "] rad";
}

// Shared by every group: evaluate both chains, accumulate, apply both gates.
class FkAgreement : public ::testing::Test
{
protected:
    void SetUp() override
    {
        std::string err;
        ASSERT_TRUE(mj_.load(&err)) << err;
    }

    Residual check(const Q& q)
    {
        Eigen::Vector3d p_mj;
        Eigen::Matrix3d R_mj;
        mj_.poseAt(q, &p_mj, &R_mj);

        const Eigen::Matrix4d T  = kin_.computeFK(q);
        const Eigen::Vector3d p_fk = T.block<3, 1>(0, 3);
        const Eigen::Matrix3d R_fk = T.block<3, 3>(0, 0);

        Residual r;
        r.q       = q;
        r.pos_mm  = (p_fk - p_mj).norm() * 1000.0;
        r.rot_deg = geodesicDeg(R_fk, R_mj);

        EXPECT_LE(r.pos_mm,  kPosHardMm)
            << "position gate: " << formatQ(q);
        EXPECT_LE(r.rot_deg, kRotHardDeg)
            << "orientation gate: " << formatQ(q);
        if (r.pos_mm > kPosWarnMm) {
            std::printf("  WARNING  position %.4f mm > %.1f mm at %s\n",
                        r.pos_mm, kPosWarnMm, formatQ(q).c_str());
        }
        return r;
    }

    // max, p99 and the worst pose. p99 is the sorted value at ceil(0.99*n)-1, so
    // for a handful of poses it degenerates to the max, which is what we want.
    static void report(const char* group, std::vector<Residual> rs)
    {
        ASSERT_FALSE(rs.empty());
        const std::size_t idx =
            static_cast<std::size_t>(std::ceil(0.99 * static_cast<double>(rs.size()))) - 1;

        std::vector<double> pos, rot;
        pos.reserve(rs.size());
        rot.reserve(rs.size());
        for (const Residual& r : rs) { pos.push_back(r.pos_mm); rot.push_back(r.rot_deg); }
        std::sort(pos.begin(), pos.end());
        std::sort(rot.begin(), rot.end());

        const Residual& worst_p = *std::max_element(
            rs.begin(), rs.end(),
            [](const Residual& a, const Residual& b) { return a.pos_mm < b.pos_mm; });
        const Residual& worst_r = *std::max_element(
            rs.begin(), rs.end(),
            [](const Residual& a, const Residual& b) { return a.rot_deg < b.rot_deg; });

        std::printf("\n[%s]  n = %zu\n", group, rs.size());
        std::printf("  position    max %.4f mm   p99 %.4f mm\n", pos.back(), pos[idx]);
        std::printf("  orientation max %.3e deg p99 %.3e deg\n", rot.back(), rot[idx]);
        std::printf("  worst position    %s -> %.4f mm\n",
                    formatQ(worst_p.q).c_str(), worst_p.pos_mm);
        std::printf("  worst orientation %s -> %.3e deg\n",
                    formatQ(worst_r.q).c_str(), worst_r.rot_deg);
    }

    MujocoFk         mj_;
    // tool_offset_z = 0: FK is reported at the flange / interface module face,
    // which is the frame pinch_site sits at.
    KinovaKinematics kin_{0.0};
};

}  // namespace

// ── P0 — all zeros ───────────────────────────────────────────────────────────
// The straight-up pose, which also exercises every pi offset on DH rows 2-7.
// It is the singular pose too (w ~ 5.7e-16), so no separate singular case.
TEST_F(FkAgreement, P0_AllZeros)
{
    const Q q{};

    // The rotation between computeFK frame 7 and pinch_site must be IDENTITY
    // here (Figure 84). This is asserted separately from the geodesic gate so a
    // frame offset reads as a frame offset rather than as a large angle, and it
    // is printed, never subtracted.
    Eigen::Vector3d p_mj;
    Eigen::Matrix3d R_mj;
    mj_.poseAt(q, &p_mj, &R_mj);
    const Eigen::Matrix3d R_fk = kin_.computeFK(q).block<3, 3>(0, 0);
    const Eigen::Matrix3d R_off = R_fk.transpose() * R_mj;

    std::printf("\n[P0] rotation offset computeFK frame 7 -> pinch_site:\n");
    for (int r = 0; r < 3; ++r) {
        std::printf("   % .12f  % .12f  % .12f\n",
                    R_off(r, 0), R_off(r, 1), R_off(r, 2));
    }
    std::printf("[P0] geodesic angle of that offset: %.3e deg\n",
                geodesicDeg(R_fk, R_mj));
    std::printf("[P0] p_fk = [%.6f %.6f %.6f] m\n",
                kin_.computeFK(q)(0, 3), kin_.computeFK(q)(1, 3), kin_.computeFK(q)(2, 3));
    std::printf("[P0] p_mj = [%.6f %.6f %.6f] m\n", p_mj.x(), p_mj.y(), p_mj.z());

    EXPECT_TRUE(R_off.isIdentity(1e-9))
        << "computeFK frame 7 and pinch_site are not the same orientation at q = 0; "
           "offset printed above. Do not compensate it.";

    report("P0 all zeros", {check(q)});
}

// ── P1 — one joint at a time, +-30 deg ───────────────────────────────────────
// Localises a reversed axis or a wrong theta offset to a single joint.
TEST_F(FkAgreement, P1_SingleJointThirtyDegrees)
{
    std::vector<Residual> rs;
    for (int j = 0; j < kNumJoints; ++j) {
        for (const double deg : {30.0, -30.0}) {
            Q q{};
            q[static_cast<std::size_t>(j)] = deg * kDegToRad;
            rs.push_back(check(q));
        }
    }
    ASSERT_EQ(rs.size(), 14u);
    report("P1 single joint +-30 deg", rs);
}

// ── P2 — random poses ────────────────────────────────────────────────────────
// Coverage of joint COMBINATIONS, which the single-joint sweep cannot reach.
TEST_F(FkAgreement, P2_RandomPoses)
{
    const SafetyBounds bounds;
    std::printf("\n[P2] std::mt19937_64 seed = %llu, %d poses\n",
                static_cast<unsigned long long>(kRandomSeed), kRandomPoses);

    std::mt19937_64 rng(kRandomSeed);
    // Limited joints stay inside SafetyBounds; continuous joints span (-pi, pi].
    std::uniform_real_distribution<double> cont(-kPi, kPi);

    std::vector<Residual> rs;
    rs.reserve(kRandomPoses);
    for (int n = 0; n < kRandomPoses; ++n) {
        Q q{};
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            if (j == 1 || j == 3 || j == 5) {
                std::uniform_real_distribution<double> lim(bounds.joint_pos_min[j],
                                                           bounds.joint_pos_max[j]);
                q[j] = lim(rng);
            } else {
                // (-pi, pi]: the distribution is [-pi, pi), so negate to move the
                // open end to the lower bound.
                q[j] = -cont(rng);
            }
        }
        rs.push_back(check(q));
    }
    report("P2 random", rs);
}

// ── P3 — just inside each limit ──────────────────────────────────────────────
// Edges that 200 uniform samples essentially never reach.
TEST_F(FkAgreement, P3_NearJointLimits)
{
    const SafetyBounds bounds;
    constexpr double kBackOff = 0.01;  // [rad] stay strictly inside the limit

    std::vector<Residual> rs;
    for (const std::size_t j : {std::size_t{1}, std::size_t{3}, std::size_t{5}}) {
        for (const int sign : {+1, -1}) {
            Q q{};
            q[j] = sign > 0 ? bounds.joint_pos_max[j] - kBackOff
                            : bounds.joint_pos_min[j] + kBackOff;
            rs.push_back(check(q));
        }
    }
    ASSERT_EQ(rs.size(), 6u);
    report("P3 near limits", rs);
}

namespace {

// The 19 Oct 2026 tool-down contact pose, as Kortex reported it: wrapped [0, 360) deg.
constexpr std::array<double, kNumJoints> kToolDownWrappedDeg{{
    357.24, 27.05, 179.26, 265.08, 1.03, 305.93, 85.99
}};

Q toolDownPose()
{
    Q q{};
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        q[j] = toSignedDeg(kToolDownWrappedDeg[j]) * kDegToRad;
    }
    return q;
}

}  // namespace

// ── P4 — the real contact pose ───────────────────────────────────────────────
TEST_F(FkAgreement, P4_ToolDownContactPose)
{
    const Q q = toolDownPose();
    std::printf("\n[P4] wrapped deg -> signed deg:\n ");
    for (std::size_t j = 0; j < kNumJoints; ++j) {
        std::printf(" %.2f->%.2f", kToolDownWrappedDeg[j],
                    toSignedDeg(kToolDownWrappedDeg[j]));
    }
    std::printf("\n");
    report("P4 tool-down pose", {check(q)});
}

// ── P5 — P4 with +2pi on the continuous joints ───────────────────────────────
// Wrapping cannot change a pose: both chains must land exactly where P4 did.
TEST_F(FkAgreement, P5_ToolDownPlusTwoPiOnContinuousJoints)
{
    const Q q4 = toolDownPose();
    Q q5 = q4;
    for (const std::size_t j : {std::size_t{0}, std::size_t{2}, std::size_t{4}, std::size_t{6}}) {
        q5[j] += 2.0 * kPi;
    }

    // Both sides agree with each other at the shifted pose ...
    const Residual r = check(q5);

    // ... and both land on P4's answer, which is the actual claim being tested.
    Eigen::Vector3d p4_mj, p5_mj;
    Eigen::Matrix3d R4_mj, R5_mj;
    mj_.poseAt(q4, &p4_mj, &R4_mj);
    mj_.poseAt(q5, &p5_mj, &R5_mj);

    const Eigen::Matrix4d T4 = kin_.computeFK(q4);
    const Eigen::Matrix4d T5 = kin_.computeFK(q5);

    const double d_mj_mm = (p5_mj - p4_mj).norm() * 1000.0;
    const double d_fk_mm = (T5.block<3, 1>(0, 3) - T4.block<3, 1>(0, 3)).norm() * 1000.0;
    const double d_mj_deg = geodesicDeg(R4_mj, R5_mj);
    const double d_fk_deg = geodesicDeg(T4.block<3, 3>(0, 0), T5.block<3, 3>(0, 0));

    std::printf("\n[P5] P5 vs P4, same side:  MuJoCo %.3e mm / %.3e deg   "
                "computeFK %.3e mm / %.3e deg\n",
                d_mj_mm, d_mj_deg, d_fk_mm, d_fk_deg);

    // Float-rounding level only: adding 2pi must not move either chain.
    EXPECT_LT(d_mj_mm,  1e-6);
    EXPECT_LT(d_fk_mm,  1e-6);
    EXPECT_LT(d_mj_deg, kRotHardDeg);
    EXPECT_LT(d_fk_deg, kRotHardDeg);

    report("P5 tool-down +2pi", {r});
}
