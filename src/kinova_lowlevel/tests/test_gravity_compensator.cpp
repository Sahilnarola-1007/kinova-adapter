// =============================================================================
// test_gravity_compensator — the tool-weight model and tare applied to the raw
// wrench before ControlCycle::step().
// =============================================================================
// Plain-language explanation: test_gravity_compensator.md, next to this file.
// Pure math, no SDK, no mock: runs in both the mock and hardware trees.
// =============================================================================

#include "kinova_lowlevel/GravityCompensator.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace kl = kinova_lowlevel;

namespace {

constexpr double kMass = 0.10;    // [kg]
constexpr double kG    = 9.81;    // [m/s^2]
constexpr double kMg   = kMass * kG;
constexpr double kNaN  = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf  = std::numeric_limits<double>::infinity();

// Trigonometric rounding only: every expected value is a closed form.
constexpr double kTol = 1e-12;

// Non-zero on every axis, so each torque component depends on the CoG.
const Eigen::Vector3d kCog(0.01, -0.02, 0.0445);   // [m], TOOL frame, from the sensor face

constexpr double kDegToRad = M_PI / 180.0;

Eigen::Matrix3d rotX(double deg) {
    return Eigen::AngleAxisd(deg * kDegToRad, Eigen::Vector3d::UnitX()).toRotationMatrix();
}
Eigen::Matrix3d rotY(double deg) {
    return Eigen::AngleAxisd(deg * kDegToRad, Eigen::Vector3d::UnitY()).toRotationMatrix();
}

// Tool +z along BASE -z: pointing at the table.
Eigen::Matrix3d toolDown()       { return rotX(180.0); }
// Tool +z along BASE +x, tool +x along BASE -z.
Eigen::Matrix3d toolHorizontal() { return rotY(90.0); }
// Third row (0.5*sqrt(3)/2, 0.5, -0.75): weight on all three tool axes.
Eigen::Matrix3d toolOblique()    { return rotX(150.0) * rotY(30.0); }

kl::Wrench6 wrench(double fx, double fy, double fz, double tx, double ty, double tz) {
    kl::Wrench6 w;
    w << fx, fy, fz, tx, ty, tz;
    return w;
}

void expectNear(const kl::Wrench6& got, const kl::Wrench6& want, double tol) {
    for (int i = 0; i < 6; ++i) {
        EXPECT_NEAR(got(i), want(i), tol) << "component " << i;
    }
}

std::array<double, kl::kNumJoints> deg(std::array<double, kl::kNumJoints> q) {
    for (double& v : q) v *= kDegToRad;
    return q;
}

// The 19 Oct 2026 tool-down hold pose, signed degrees.
const std::array<double, kl::kNumJoints> kHoldPose =
    deg({-2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99});

}  // namespace

// ─── gravityWrench: hand-computed ────────────────────────────────────────────

TEST(GravityWrench, ToolDownIsWeightAlongPlusToolZ)
{
    const kl::GravityCompensator gc(kMass, kCog);
    // F = (0, 0, mg); tau = c x F = (cy*mg, -cx*mg, 0).
    expectNear(gc.gravityWrench(toolDown()),
               wrench(0.0, 0.0, kMg, -0.02 * kMg, -0.01 * kMg, 0.0), kTol);
}

TEST(GravityWrench, ToolHorizontalIsWeightAlongPlusToolX)
{
    const kl::GravityCompensator gc(kMass, kCog);
    // F = (mg, 0, 0); tau = c x F = (0, cz*mg, -cy*mg).
    expectNear(gc.gravityWrench(toolHorizontal()),
               wrench(kMg, 0.0, 0.0, 0.0, 0.0445 * kMg, 0.02 * kMg), kTol);
}

TEST(GravityWrench, ObliqueSplitsWeightOverAllThreeAxes)
{
    const kl::GravityCompensator gc(kMass, kCog);
    // F = -mg * (sqrt(3)/4, 1/2, -3/4).
    const double fx = -kMg * std::sqrt(3.0) / 4.0;
    const double fy = -kMg * 0.5;
    const double fz =  kMg * 0.75;
    // tau = c x F, written out component by component.
    const double tx = -0.02 * fz - 0.0445 * fy;
    const double ty = 0.0445 * fx - 0.01 * fz;
    const double tz = 0.01 * fy - (-0.02) * fx;
    expectNear(gc.gravityWrench(toolOblique()), wrench(fx, fy, fz, tx, ty, tz), kTol);
}

TEST(GravityWrench, ForceMagnitudeIsMgAtEveryPose)
{
    const kl::GravityCompensator gc(kMass, kCog);
    for (const Eigen::Matrix3d& R : {toolDown(), toolHorizontal(), toolOblique()}) {
        EXPECT_NEAR(gc.gravityWrench(R).head<3>().norm(), kMg, kTol);
    }
}

TEST(GravityWrench, TorqueIsCogCrossForce)
{
    // Checked through properties rather than by re-evaluating c x F: the torque
    // is perpendicular to both c and F, its size is |c||F|sin(angle), and it
    // vanishes when the CoG sits on the sensor face.
    const kl::GravityCompensator gc(kMass, kCog);
    const kl::GravityCompensator gc_zero(kMass, Eigen::Vector3d::Zero());
    for (const Eigen::Matrix3d& R : {toolDown(), toolHorizontal(), toolOblique()}) {
        const kl::Wrench6 w = gc.gravityWrench(R);
        const Eigen::Vector3d F = w.head<3>();
        const Eigen::Vector3d tau = w.tail<3>();
        EXPECT_NEAR(tau.dot(F), 0.0, kTol);
        EXPECT_NEAR(tau.dot(kCog), 0.0, kTol);
        const double sin_angle = std::sqrt(1.0 - std::pow(kCog.dot(F) / (kCog.norm() * F.norm()), 2));
        EXPECT_NEAR(tau.norm(), kCog.norm() * F.norm() * sin_angle, kTol);
        EXPECT_GT(tau.norm(), 0.0);

        const kl::Wrench6 w0 = gc_zero.gravityWrench(R);
        EXPECT_EQ(w0.tail<3>(), Eigen::Vector3d::Zero());
        EXPECT_EQ(w0.head<3>(), F);
    }
}

// ─── tare, then compensate at another pose ───────────────────────────────────

TEST(TareAndCompensate, TareAtOnePoseCompensatesExactlyAtAnother)
{
    // Raw readings generated from the exact model plus a constant sensor offset,
    // which is what BIAS_SET at an earlier pose leaves behind. Two samples
    // symmetric about the offset, so the mean is the offset itself.
    kl::GravityCompensator gc(kMass, kCog);
    const kl::Wrench6 offset = wrench(0.3, -0.7, 1.1, 0.02, -0.04, 0.005);
    const kl::Wrench6 jitter = wrench(0.01, -0.02, 0.03, 0.001, 0.002, -0.003);
    const kl::Wrench6 model_a = gc.gravityWrench(toolDown());

    ASSERT_TRUE(gc.tare({model_a + offset + jitter, model_a + offset - jitter}, toolDown()));
    expectNear(gc.bias(), offset, 1e-15);

    for (const Eigen::Matrix3d& R_b : {toolHorizontal(), toolOblique(), toolDown()}) {
        const kl::Wrench6 raw_b = gc.gravityWrench(R_b) + offset;
        kl::Wrench6 out;
        ASSERT_TRUE(gc.compensate(raw_b, R_b, out));
        EXPECT_LT(out.cwiseAbs().maxCoeff(), 1e-9);
    }
}

TEST(TareAndCompensate, ContactForceSurvivesCompensation)
{
    // What is not weight or offset must come through unchanged.
    kl::GravityCompensator gc(kMass, kCog);
    const kl::Wrench6 offset = wrench(0.3, -0.7, 1.1, 0.02, -0.04, 0.005);
    ASSERT_TRUE(gc.tare({gc.gravityWrench(toolDown()) + offset}, toolDown()));

    const kl::Wrench6 contact = wrench(0.0, 0.0, -5.0, 0.1, -0.2, 0.0);
    kl::Wrench6 out;
    ASSERT_TRUE(gc.compensate(gc.gravityWrench(toolOblique()) + offset + contact,
                              toolOblique(), out));
    expectNear(out, contact, 1e-9);
}

// ─── the q entry points equal the R ones exactly ─────────────────────────────

TEST(AtJointPose, CompensateAtEqualsCompensateWithComputeFkRotation)
{
    const KinovaKinematics kin;
    const std::vector<std::array<double, kl::kNumJoints>> poses = {
        kHoldPose,
        deg({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}),
        deg({30.0, -40.0, 10.0, 70.0, -20.0, 45.0, -60.0}),
    };
    const kl::Wrench6 raw = wrench(0.2, -0.4, 1.3, 0.01, -0.03, 0.02);

    for (const auto& q : poses) {
        const Eigen::Matrix3d R = kin.computeFK(q).topLeftCorner<3, 3>();

        kl::GravityCompensator by_q(kMass, kCog);
        kl::GravityCompensator by_r(kMass, kCog);
        ASSERT_TRUE(by_q.tareAt({raw}, q));
        ASSERT_TRUE(by_r.tare({raw}, R));
        EXPECT_EQ(by_q.bias(), by_r.bias());

        kl::Wrench6 out_q, out_r;
        ASSERT_TRUE(by_q.compensateAt(raw, q, out_q));
        ASSERT_TRUE(by_r.compensate(raw, R, out_r));
        EXPECT_EQ(out_q, out_r);
    }
}

// ─── refusals ────────────────────────────────────────────────────────────────

TEST(Refusals, ConstructorRejectsBadParameters)
{
    EXPECT_THROW(kl::GravityCompensator(-0.01, kCog), std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kNaN, kCog), std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kInf, kCog), std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kMass, Eigen::Vector3d(0.0, kNaN, 0.0)),
                 std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kMass, Eigen::Vector3d(0.0, 0.0, kInf)),
                 std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kMass, kCog, kNaN), std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kMass, kCog, kInf), std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kMass, kCog, 0.0), std::invalid_argument);
    EXPECT_THROW(kl::GravityCompensator(kMass, kCog, -kG), std::invalid_argument);
}

TEST(Refusals, AccessorsReportTheConstructorParameters)
{
    const kl::GravityCompensator by_default(kMass, kCog);
    EXPECT_EQ(by_default.mass(), kMass);
    EXPECT_EQ(by_default.g(), 9.81);

    const kl::GravityCompensator explicit_g(kMass, kCog, 9.80665);
    EXPECT_EQ(explicit_g.g(), 9.80665);
}

TEST(Refusals, ZeroMassIsAllowedAndOnlyRemovesTheBias)
{
    kl::GravityCompensator gc(0.0, kCog);
    EXPECT_EQ(gc.gravityWrench(toolOblique()), kl::Wrench6::Zero());

    const kl::Wrench6 offset = wrench(0.3, -0.7, 1.1, 0.02, -0.04, 0.005);
    ASSERT_TRUE(gc.tare({offset}, toolDown()));
    kl::Wrench6 out;
    ASSERT_TRUE(gc.compensate(offset, toolOblique(), out));
    EXPECT_EQ(out, kl::Wrench6::Zero());
}

TEST(Refusals, CompensateBeforeTareIsRefused)
{
    const kl::GravityCompensator gc(kMass, kCog);
    const kl::Wrench6 sentinel = kl::Wrench6::Constant(42.0);
    kl::Wrench6 out = sentinel;
    EXPECT_FALSE(gc.tared());
    EXPECT_FALSE(gc.compensate(kl::Wrench6::Zero(), toolDown(), out));
    EXPECT_FALSE(gc.compensateAt(kl::Wrench6::Zero(), kHoldPose, out));
    EXPECT_EQ(out, sentinel);
}

TEST(Refusals, BadTareLeavesTheBiasUnchanged)
{
    kl::GravityCompensator gc(kMass, kCog);

    // Before any good tare: still untared.
    EXPECT_FALSE(gc.tare({}, toolDown()));
    EXPECT_FALSE(gc.tared());

    const kl::Wrench6 offset = wrench(0.3, -0.7, 1.1, 0.02, -0.04, 0.005);
    ASSERT_TRUE(gc.tare({gc.gravityWrench(toolDown()) + offset}, toolDown()));
    const kl::Wrench6 good_bias = gc.bias();

    kl::Wrench6 bad = kl::Wrench6::Zero();
    bad(4) = kNaN;
    Eigen::Matrix3d bad_R = toolDown();
    bad_R(1, 2) = kInf;
    std::array<double, kl::kNumJoints> bad_q = kHoldPose;
    bad_q[3] = kNaN;

    EXPECT_FALSE(gc.tare({}, toolDown()));
    EXPECT_FALSE(gc.tare({kl::Wrench6::Zero(), bad}, toolDown()));
    EXPECT_FALSE(gc.tare({kl::Wrench6::Zero()}, bad_R));
    EXPECT_FALSE(gc.tareAt({}, kHoldPose));
    EXPECT_FALSE(gc.tareAt({kl::Wrench6::Zero()}, bad_q));

    EXPECT_TRUE(gc.tared());
    EXPECT_EQ(gc.bias(), good_bias);
}

TEST(Refusals, NonFiniteInputToCompensateLeavesOutUnchanged)
{
    kl::GravityCompensator gc(kMass, kCog);
    ASSERT_TRUE(gc.tare({gc.gravityWrench(toolDown())}, toolDown()));

    kl::Wrench6 bad_raw = kl::Wrench6::Zero();
    bad_raw(2) = kNaN;
    Eigen::Matrix3d bad_R = toolDown();
    bad_R(0, 0) = kNaN;
    std::array<double, kl::kNumJoints> bad_q = kHoldPose;
    bad_q[0] = kInf;

    const kl::Wrench6 sentinel = kl::Wrench6::Constant(42.0);
    kl::Wrench6 out = sentinel;
    EXPECT_FALSE(gc.compensate(bad_raw, toolDown(), out));
    EXPECT_FALSE(gc.compensate(kl::Wrench6::Zero(), bad_R, out));
    EXPECT_FALSE(gc.compensateAt(bad_raw, kHoldPose, out));
    EXPECT_FALSE(gc.compensateAt(kl::Wrench6::Zero(), bad_q, out));
    EXPECT_EQ(out, sentinel);
}
