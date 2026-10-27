// =============================================================================
// test_ft_sign — the MuJoCo ft_site -> f_tool map
// =============================================================================
// Establishes, by measurement, the one fixed map from MuJoCo's raw ft_site reading
// to the f_tool that ControlCycle::step() expects: components in the computeFK TOOL
// frame, force ON the tool, raw sign, pressing -> NEGATIVE f_tool.z.
//
// The map is sensorToTool() in kinova_sim/SensorToTool.hpp and it has exactly two
// factors, tested separately here because they fail in different ways:
//
//   · Rz(-90 deg) — the sensor mount. A press cannot catch an error in this factor
//     (a press is pure z), so PressGivesNegativeToolFz is NOT sufficient evidence.
//     SidewaysForceMapsToToolXThenY and TorqueAboutToolZIsPositive exist for that,
//     and HardwareTableMapping pins the substitution to the driver's own mapping.
//   · the overall negation — MuJoCo reports the load the parent carries, which
//     opposes the load on the tool.
//
// If a sign here ever comes out wrong the fix is NOT a sign flip in this file, in
// ControlCycle, or in the driver: it is a wrong model or a wrong map, and the
// numbers printed below are what identifies which.
//
// Every reading is TARED — the free-space reading at the same pose is subtracted —
// because MuJoCo's force sensor includes the weight of the whole subtree distal to
// the measuring plane, measured, not assumed. The real MAE is tared the same way at
// bring-up.
//
// Units: radians, metres, newtons, seconds. Joint values reach qpos by joint NAME
// through jnt_qposadr, never by index.
// =============================================================================

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <kinova_sim/SensorToTool.hpp>
#include <kinova_kinematics/KinovaKinematics.hpp>

#include <eigen3/Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

constexpr int    kNumJoints = 7;
constexpr double kPi        = 3.14159265358979323846;
constexpr double kDegToRad  = kPi / 180.0;

// The 19 Oct tool-down pose, signed degrees. Kortex reports and accepts wrapped
// [0, 360) (vendor Q2/Q3); these are the signed values that go into qpos and ctrl,
// which is the same domain gen3.xml's keyframes use.
constexpr std::array<double, kNumJoints> kToolDownDeg = {
    -2.76, 27.05, 179.26, -94.92, 1.03, -54.07, 85.99
};

// Settling, in 1 ms steps. Free space converges in about 1000 (|qvel| ~1e-9 by then),
// but a press does NOT: measured 24.28 N at 500 steps against 21.33 N at 5000, because
// the contact keeps yielding while the arm settles onto it. 500 steps would have
// reported an unconverged force as a steady one, so the two cases get different
// budgets and every run asserts convergence through kSettledQvel.
constexpr int kFreeSettleSteps  = 2000;
constexpr int kPressSettleSteps = 5000;

// ||qvel||_2 below which the state is called steady [rad/s]. Free space reaches ~1e-9
// and a settled press ~1e-5; 1e-3 is far above both and far below the ~2e-2 seen early
// in a transient, so it separates settled from still-moving without being brittle.
constexpr double kSettledQvel = 1e-3;

// Scene geometry, mirrored from insertion_scene.xml so a drifting model fails here
// instead of silently changing what every other test in this file measures.
constexpr double kNominalClearanceM = 0.010;
constexpr double kClearanceTolM     = 1e-4;

// How far to drop the block for a free-space reading. Far more than the arm can
// reach down at this pose, so "no contact" needs no further argument.
constexpr double kBlockDropM = 0.5;

// Raise the block by the clearance plus this, so the bar would overlap the block by
// 1 mm if the arm were rigid. It is not — the servo yields — so the ACTUAL
// penetration is measured from the contact rather than assumed to be 1 mm.
constexpr double kCommandedOverlapM = 0.001;

// Agreement gates for the two wrench checks below. kSidewaysForceN [N] is the pull
// applied along tool +x and +y (and, scaled, the torque about tool +z): each tared
// f_tool component must land within kSidewaysTolFrac of it, so a transposed or
// sign-flipped axis in the map shows up as a component on the wrong axis.
// kContactTolFrac bounds |f_tool.z| [N, tool frame] against the independently summed
// contact normal force, and also bounds the lateral f_tool magnitude during a press,
// which must stay near zero for the press to count as quasi-static.
constexpr double kSidewaysForceN   = 5.0;
constexpr double kSidewaysTolFrac  = 0.05;   // 5 %
constexpr double kContactTolFrac   = 0.10;   // 10 %
// The tighter of the two agreement gates: the press magnitude must match the summed
// contact force within 1 %. Measured 0.29 %, so both are asserted.
constexpr double kTightContactTolFrac = 0.01;   // 1 %
constexpr double kFrameGateDeg     = 0.01;

constexpr double kToolZTorqueNm = 0.5;

// Guard band on the realised contact stiffness [N/mm]; see the press test.
constexpr double kStiffnessMinNPerMm = 4.0;
constexpr double kStiffnessMaxNPerMm = 12.0;

using Q = std::array<double, kNumJoints>;

Q toolDownRad()
{
    Q q{};
    for (int j = 0; j < kNumJoints; ++j) q[static_cast<size_t>(j)] = kToolDownDeg[static_cast<size_t>(j)] * kDegToRad;
    return q;
}

// Geodesic angle of R_a^T * R_b in degrees. Same construction as geodesicDeg() in
// test_fk_agreement.cpp; the clamp guards acos against FP drift past ±1.
double geodesicDeg(const Eigen::Matrix3d& R_a, const Eigen::Matrix3d& R_b)
{
    const Eigen::Matrix3d R_err = R_a.transpose() * R_b;
    double c = (R_err.trace() - 1.0) / 2.0;
    c = std::clamp(c, -1.0, 1.0);
    return std::acos(c) * 180.0 / kPi;
}

struct ModelDeleter { void operator()(mjModel* m) const noexcept { mj_deleteModel(m); } };
struct DataDeleter  { void operator()(mjData*  d) const noexcept { mj_deleteData(d);  } };

// Owns the MuJoCo side and every name->id lookup, so no test indexes qpos,
// sensordata or body_pos positionally.
class Rig
{
public:
    Rig()
    {
        const std::string path =
            std::string(KINOVA_SIM_MODELS_DIR) + "/gen3/insertion_scene.xml";

        char err[1000] = "";
        model_.reset(mj_loadXML(path.c_str(), nullptr, err, sizeof(err)));
        if (!model_) throw std::runtime_error("mj_loadXML failed: " + std::string(err));
        data_.reset(mj_makeData(model_.get()));
        if (!data_) throw std::runtime_error("mj_makeData failed");

        block_body_ = id(mjOBJ_BODY,   "block");
        tool_body_  = id(mjOBJ_BODY,   "tool");
        bar_geom_   = id(mjOBJ_GEOM,   "handle_bar");
        block_geom_ = id(mjOBJ_GEOM,   "block_top");
        ft_site_    = id(mjOBJ_SITE,   "ft_site");
        tip_site_   = id(mjOBJ_SITE,   "tool_tip");
        force_adr_  = model_->sensor_adr[id(mjOBJ_SENSOR, "ft_force")];
        torque_adr_ = model_->sensor_adr[id(mjOBJ_SENSOR, "ft_torque")];

        for (int j = 0; j < kNumJoints; ++j)
        {
            const int jid = id(mjOBJ_JOINT, "joint_" + std::to_string(j + 1));
            qadr_[static_cast<size_t>(j)] = model_->jnt_qposadr[jid];
        }

        // The block is a static body, so its world pose comes from body_pos every
        // mj_kinematics call. Moving it between runs is a fixture manoeuvre, not a
        // model edit, hence the nominal z is captured once here and restored by dz.
        block_z_nominal_ = model_->body_pos[3 * block_body_ + 2];
    }

    const mjModel* model() const { return model_.get(); }
    const mjData*  data()  const { return data_.get();  }

    /// Place the block at nominal + dz, hold the tool-down pose, run `steps` of
    /// dynamics with an optional external wrench on body `tool` (world frame).
    void run(double dz, int steps,
             const Eigen::Vector3d& f_world = Eigen::Vector3d::Zero(),
             const Eigen::Vector3d& t_world = Eigen::Vector3d::Zero())
    {
        model_->body_pos[3 * block_body_ + 2] = block_z_nominal_ + dz;

        mj_resetData(model_.get(), data_.get());
        const Q q = toolDownRad();
        for (int j = 0; j < kNumJoints; ++j)
        {
            data_->qpos[qadr_[static_cast<size_t>(j)]] = q[static_cast<size_t>(j)];
            data_->ctrl[j] = q[static_cast<size_t>(j)];
        }
        for (int k = 0; k < 3; ++k)
        {
            data_->xfrc_applied[6 * tool_body_ + k]     = f_world(k);
            data_->xfrc_applied[6 * tool_body_ + 3 + k] = t_world(k);
        }
        for (int s = 0; s < steps; ++s) mj_step(model_.get(), data_.get());
    }

    /// Kinematics only, at exactly the commanded pose: no servo gap, no contact.
    void poseOnly()
    {
        mj_resetData(model_.get(), data_.get());
        const Q q = toolDownRad();
        for (int j = 0; j < kNumJoints; ++j)
            data_->qpos[qadr_[static_cast<size_t>(j)]] = q[static_cast<size_t>(j)];
        mj_kinematics(model_.get(), data_.get());
    }

    Eigen::Vector3d rawForce() const
    {
        return Eigen::Vector3d(data_->sensordata[force_adr_ + 0],
                               data_->sensordata[force_adr_ + 1],
                               data_->sensordata[force_adr_ + 2]);
    }

    Eigen::Vector3d rawTorque() const
    {
        return Eigen::Vector3d(data_->sensordata[torque_adr_ + 0],
                               data_->sensordata[torque_adr_ + 1],
                               data_->sensordata[torque_adr_ + 2]);
    }

    kinova_sim::ToolWrench toolWrench() const
    {
        return kinova_sim::sensorToTool(rawForce(), rawTorque());
    }

    Eigen::Matrix3d siteRotation(int site_id) const
    {
        Eigen::Matrix3d R;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) R(r, c) = data_->site_xmat[9 * site_id + 3 * r + c];
        return R;
    }

    Eigen::Vector3d sitePos(int site_id) const
    {
        return Eigen::Vector3d(data_->site_xpos[3 * site_id + 0],
                               data_->site_xpos[3 * site_id + 1],
                               data_->site_xpos[3 * site_id + 2]);
    }

    /// Summed normal force over bar<->block contacts [N], and the deepest
    /// penetration [m] (positive = penetrating). Both zero when not in contact.
    void contactSummary(double& normal_sum_n, double& penetration_m, int& n_contacts) const
    {
        normal_sum_n  = 0.0;
        penetration_m = 0.0;
        n_contacts    = 0;
        for (int i = 0; i < data_->ncon; ++i)
        {
            const mjContact& c = data_->contact[i];
            const bool is_bar_block =
                (c.geom[0] == bar_geom_   && c.geom[1] == block_geom_) ||
                (c.geom[0] == block_geom_ && c.geom[1] == bar_geom_);
            if (!is_bar_block) continue;

            mjtNum f[6] = {0, 0, 0, 0, 0, 0};
            mj_contactForce(model_.get(), data_.get(), i, f);
            normal_sum_n += f[0];
            penetration_m = std::max(penetration_m, -static_cast<double>(c.dist));
            ++n_contacts;
        }
    }

    /// ||qvel||_2 [rad/s] — how the "steady press" precondition is checked.
    double qvelNorm() const
    {
        double s = 0.0;
        for (int i = 0; i < model_->nv; ++i) s += data_->qvel[i] * data_->qvel[i];
        return std::sqrt(s);
    }

    double blockTopZ() const
    {
        return model_->body_pos[3 * block_body_ + 2]
             + model_->geom_size[3 * block_geom_ + 2];
    }

    int tipSite() const { return tip_site_; }
    int ftSite()  const { return ft_site_;  }

private:
    int id(mjtObj type, const std::string& name) const
    {
        const int i = mj_name2id(model_.get(), type, name.c_str());
        if (i < 0) throw std::runtime_error("no such MuJoCo object: " + name);
        return i;
    }

    std::unique_ptr<mjModel, ModelDeleter> model_;
    std::unique_ptr<mjData,  DataDeleter>  data_;

    int block_body_ = -1, tool_body_ = -1;
    int bar_geom_   = -1, block_geom_ = -1;
    int ft_site_    = -1, tip_site_   = -1;
    int force_adr_  = -1, torque_adr_ = -1;
    std::array<int, kNumJoints> qadr_{};
    double block_z_nominal_ = 0.0;
};

class FtSign : public ::testing::Test
{
protected:
    Rig              rig_;
    KinovaKinematics kin_{0.0};   // rotation only; independent of tool_offset_z

    /// Free-space reading at the tool-down pose: the tare every other reading uses.
    kinova_sim::ToolWrench tare()
    {
        rig_.run(-kBlockDropM, kFreeSettleSteps);
        return rig_.toolWrench();
    }

    Eigen::Matrix3d fkRotation()
    {
        return kin_.getRotation(kin_.computeFK(toolDownRad()));
    }
};

// ── 1. The rotation factor, against the driver's own mapping ─────────────────
// Pure algebra, no MuJoCo: given a raw reading, sensorToTool must reproduce the
// hardware driver's sensor -> tool mapping once the negation is accounted for.
// That mapping is written on the NEGATED raw reading, which is the sim's stand-in
// for the raw hardware packet.
TEST(SensorToToolMap, HardwareTableMapping)
{
    const Eigen::Vector3d f_raw(1.0, 2.0, 3.0);
    const Eigen::Vector3d t_raw(0.1, 0.2, 0.3);

    const kinova_sim::ToolWrench w = kinova_sim::sensorToTool(f_raw, t_raw);

    // The hardware-equivalent sensor packet.
    const Eigen::Vector3d f_s = -f_raw;
    const Eigen::Vector3d t_s = -t_raw;

    EXPECT_DOUBLE_EQ(w.force.x(),   f_s.y());   // fx_tool =  fy_s
    EXPECT_DOUBLE_EQ(w.force.y(),  -f_s.x());   // fy_tool = -fx_s
    EXPECT_DOUBLE_EQ(w.force.z(),   f_s.z());   // fz_tool =  fz_s
    EXPECT_DOUBLE_EQ(w.torque.x(),  t_s.y());   // tx_tool =  ty_s
    EXPECT_DOUBLE_EQ(w.torque.y(), -t_s.x());   // ty_tool = -tx_s
    EXPECT_DOUBLE_EQ(w.torque.z(),  t_s.z());   // tz_tool =  tz_s
}

// A pure press is invariant under Rz(any angle), so it can never detect a wrong
// mount rotation. Stated as a test so the claim is not just a comment.
TEST(SensorToToolMap, PressAloneCannotDetectAWrongMountRotation)
{
    const Eigen::Vector3d press_only(0.0, 0.0, 7.0);
    const Eigen::Vector3d no_torque = Eigen::Vector3d::Zero();
    const kinova_sim::ToolWrench w = kinova_sim::sensorToTool(press_only, no_torque);
    const kinova_sim::ToolWrench w_rotated =
        kinova_sim::sensorToTool(kinova_sim::rotZneg90(press_only), no_torque);

    EXPECT_DOUBLE_EQ(w.force.z(), w_rotated.force.z());
    EXPECT_LT(w.force.z(), 0.0);
}

// ── 2. ft_site really is the tool frame turned by Rz(-90 deg) ────────────────
// This checks the XML against the map's assumption. The site's quat and
// sensorToTool's rotation cancel, so flipping both together leaves every force in
// this file unchanged; only a hand press on hardware settles the physical mounting.
TEST_F(FtSign, SiteFrameIsToolFrameTimesRzNeg90)
{
    rig_.poseOnly();

    const Eigen::Matrix3d R_ft = rig_.siteRotation(rig_.ftSite());

    Eigen::Matrix3d Rz_neg90;
    Rz_neg90 <<  0.0,  1.0, 0.0,
                -1.0,  0.0, 0.0,
                 0.0,  0.0, 1.0;
    const Eigen::Matrix3d R_expected = fkRotation() * Rz_neg90;

    const double err_deg = geodesicDeg(R_expected, R_ft);
    std::printf("[ft frame ] computeFK(q)*Rz(-90) vs ft_site: %.3e deg (gate %.2f)\n",
                err_deg, kFrameGateDeg);
    EXPECT_LT(err_deg, kFrameGateDeg);
}

// The scene's block position is derived from tool_tip, so guard the derivation:
// a tool-geometry change that nobody re-derived shows up here first.
TEST_F(FtSign, NominalBlockClearanceIsTenMillimetres)
{
    rig_.poseOnly();
    const double gap = rig_.sitePos(rig_.tipSite()).z() - rig_.blockTopZ();
    std::printf("[clearance] tool_tip above block top: %.6f m (expected %.3f)\n",
                gap, kNominalClearanceM);
    EXPECT_NEAR(gap, kNominalClearanceM, kClearanceTolM);
}

// The position servos hold q against gravity with a steady-state error, so the tip
// hangs below where the commanded pose puts it. Reported, not corrected: Menagerie's
// kp 2000/500 are the model's servo properties, to be randomised later and never
// fitted. The number matters because it is larger than the 10 mm clearance budget
// suggests, so a "1 mm commanded overlap" is in truth several mm of approach, which
// the closed-loop runs need to know.
TEST_F(FtSign, GravitySagAtHoldIsReported)
{
    rig_.poseOnly();
    const double tip_commanded = rig_.sitePos(rig_.tipSite()).z();

    rig_.run(-kBlockDropM, kFreeSettleSteps);
    const double tip_held = rig_.sitePos(rig_.tipSite()).z();
    const double sag_m    = tip_commanded - tip_held;

    std::printf("[sag      ] tool_tip commanded z=%.6f held z=%.6f -> sag %.3f mm\n",
                tip_commanded, tip_held, sag_m * 1000.0);

    EXPECT_GT(sag_m, 0.0) << "a position servo holding this pose against gravity "
                             "cannot have zero steady-state error";
    EXPECT_LT(sag_m, 0.020) << "sag past 20 mm would mean the servo is not holding";
}

// ── 3. The press: sign, magnitude, and the resulting contact stiffness ───────
TEST_F(FtSign, PressGivesNegativeToolFzMatchingContactForce)
{
    const kinova_sim::ToolWrench free_w = tare();
    std::printf("[tare     ] raw F_free = [% .5f % .5f % .5f] N\n",
                rig_.rawForce().x(), rig_.rawForce().y(), rig_.rawForce().z());
    std::printf("[tare     ] f_tool     = [% .5f % .5f % .5f] N\n",
                free_w.force.x(), free_w.force.y(), free_w.force.z());

    rig_.run(kNominalClearanceM + kCommandedOverlapM, kPressSettleSteps);

    const Eigen::Vector3d f_tool = rig_.toolWrench().force - free_w.force;
    double normal_sum = 0.0, penetration = 0.0;
    int    n_contacts = 0;
    rig_.contactSummary(normal_sum, penetration, n_contacts);

    // "Steady press" is a precondition of the magnitude comparison below, not an
    // assumption: an unconverged press reads several N high.
    std::printf("[press    ] ||qvel|| = %.3e rad/s (gate %.0e)\n",
                rig_.qvelNorm(), kSettledQvel);
    ASSERT_LT(rig_.qvelNorm(), kSettledQvel) << "press never settled";

    std::printf("[press    ] raw F       = [% .5f % .5f % .5f] N\n",
                rig_.rawForce().x(), rig_.rawForce().y(), rig_.rawForce().z());
    std::printf("[press    ] tared f_tool= [% .5f % .5f % .5f] N\n",
                f_tool.x(), f_tool.y(), f_tool.z());
    std::printf("[press    ] contacts=%d  summed normal=%.5f N  penetration=%.6f m\n",
                n_contacts, normal_sum, penetration);

    ASSERT_GT(n_contacts, 0) << "no bar/block contact: the press never happened";

    // The whole point of this test.
    EXPECT_LT(f_tool.z(), 0.0);

    // Magnitude against an independent measure of the same force. The tool z axis
    // is 4 deg off world vertical at this pose (z_tool.z_base = -0.9976), so a
    // ~0.2 % projection difference is expected and sits well inside the gate.
    EXPECT_NEAR(std::abs(f_tool.z()), normal_sum, kContactTolFrac * normal_sum);
    EXPECT_NEAR(std::abs(f_tool.z()), normal_sum, kTightContactTolFrac * normal_sum)
        << "magnitude must match the summed contact force within 1 %";

    // Contact stiffness actually realised at this operating point. The pair's solref
    // was calibrated to put this at ~7 N/mm, the measured rigid surface, so the band
    // is a guard against a model change silently moving it — NOT a fitted target, and
    // deliberately wide because this property gets randomised over 0.5-7 N/mm later.
    ASSERT_GT(penetration, 0.0);
    const double stiffness_n_per_mm = std::abs(f_tool.z()) / (penetration * 1000.0);
    std::printf("[press    ] effective contact stiffness = %.3f N/mm "
                "(|f_tool.z| / penetration; scene targets ~7)\n", stiffness_n_per_mm);
    EXPECT_GT(stiffness_n_per_mm, kStiffnessMinNPerMm);
    EXPECT_LT(stiffness_n_per_mm, kStiffnessMaxNPerMm);

    // The press is quasi-static only if the lateral channels stayed quiet; a
    // sliding or chattering bar would invalidate the magnitude comparison above.
    EXPECT_LT(f_tool.head<2>().norm(), kContactTolFrac * normal_sum);
}

// ── 4. The rotation factor in the model, which the press cannot reach ───────
TEST_F(FtSign, SidewaysForceMapsToToolXThenY)
{
    const kinova_sim::ToolWrench free_w = tare();
    const Eigen::Matrix3d R_base_tool = fkRotation();

    struct Case { int axis; const char* name; };
    const Case cases[] = {{0, "tool +x"}, {1, "tool +y"}};

    for (const Case& c : cases)
    {
        Eigen::Vector3d dir_tool = Eigen::Vector3d::Zero();
        dir_tool(c.axis) = 1.0;

        // xfrc_applied is a world-frame wrench, so rotate the tool-frame direction
        // out through the measured FK rotation.
        const Eigen::Vector3d f_world = R_base_tool * (kSidewaysForceN * dir_tool);
        rig_.run(-kBlockDropM, kFreeSettleSteps, f_world);

        const Eigen::Vector3d f_tool = rig_.toolWrench().force - free_w.force;
        std::printf("[%-8s] tared f_tool = [% .5f % .5f % .5f] N  (expect %.1f on %s)\n",
                    c.name, f_tool.x(), f_tool.y(), f_tool.z(), kSidewaysForceN, c.name);

        const double tol = kSidewaysTolFrac * kSidewaysForceN;
        for (int k = 0; k < 3; ++k)
        {
            const double expected = (k == c.axis) ? kSidewaysForceN : 0.0;
            EXPECT_NEAR(f_tool(k), expected, tol)
                << "component " << k << " under a " << c.name << " pull";
        }
    }
}

TEST_F(FtSign, TorqueAboutToolZIsPositive)
{
    const kinova_sim::ToolWrench free_w = tare();
    const Eigen::Matrix3d R_base_tool = fkRotation();

    const Eigen::Vector3d t_world = R_base_tool * Eigen::Vector3d(0.0, 0.0, kToolZTorqueNm);
    rig_.run(-kBlockDropM, kFreeSettleSteps, Eigen::Vector3d::Zero(), t_world);

    const Eigen::Vector3d t_tool = rig_.toolWrench().torque - free_w.torque;
    std::printf("[torque z ] tared t_tool = [% .5f % .5f % .5f] N.m  (expect %.2f on z)\n",
                t_tool.x(), t_tool.y(), t_tool.z(), kToolZTorqueNm);

    EXPECT_GT(t_tool.z(), 0.0);
    EXPECT_NEAR(t_tool.z(), kToolZTorqueNm, kSidewaysTolFrac * kToolZTorqueNm);
}

}  // namespace
