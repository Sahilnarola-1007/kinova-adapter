// =============================================================================
// test_model_loads — structural guards on the copied model and the scene
// =============================================================================
// Covers the model guards: joint ranges cover SafetyBounds, no actuator is
// ctrl-limited, and the scene timestep. The FK agreement poses are in
// test_fk_agreement.
//
// Which model each test loads is part of what it checks, so every test names
// its own file. Only the first loads gen3.xml alone, to check the vendored
// description as copied; the rest load insertion_scene.xml, the model the sim
// runner steps, so a guard holds for the whole assembled model.
//
// Everything is resolved by NAME through mj_name2id, never by index: the joint
// and actuator order in the XML is not a contract, and the sim backend has to read the joint
// count from the model for the same reason.
//
// Units: radians. The model path comes from KINOVA_SIM_MODELS_DIR, which CMake
// points at the SOURCE tree so these tests never depend on the install step
// having run. sim_smoke uses the installed share path instead.
// =============================================================================

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <kinova_kinematics/SafetyFilter.hpp>

#include <array>
#include <memory>
#include <string>

namespace {

constexpr int kGen3NumJoints = 7;

// MuJoCo's 1 kHz step. kDtS is defined in kinova_lowlevel/src/step1_loop.cpp
// (anonymous namespace, inside a .cpp), so it cannot be included from here.
// A shared header will replace it; this local copy goes away then.
constexpr double kExpectedTimestepS = 0.001;

// The three limited joints, and their index into SafetyBounds' per-joint arrays.
struct LimitedJoint {
    const char* name;
    std::size_t bounds_index;
};
constexpr std::array<LimitedJoint, 3> kLimitedJoints{{
    {"joint_2", 1}, {"joint_4", 3}, {"joint_6", 5}
}};

// Joints the project treats as continuous: SafetyBounds uses the +-1e9 sentinel
// there, so a MuJoCo limit on one would be a constraint with nothing above it.
constexpr std::array<const char*, 4> kContinuousJoints{{
    "joint_1", "joint_3", "joint_5", "joint_7"
}};

struct ModelDeleter {
    void operator()(mjModel* m) const noexcept { mj_deleteModel(m); }
};
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;

// Absolute paths only: a relative path makes MuJoCo resolve a nested <include>
// against a doubled directory.
std::string modelsDir() { return std::string(KINOVA_SIM_MODELS_DIR); }

ModelPtr load(const std::string& path)
{
    char error[1024] = "";
    ModelPtr model(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
    EXPECT_NE(model, nullptr) << "mj_loadXML failed for " << path << ": " << error;
    return model;
}

}  // namespace

// ── Loads gen3.xml directly: the vendored robot description on its own ───────

TEST(Gen3Xml, LoadsWithSevenJointsAndActuators)
{
    const ModelPtr model = load(modelsDir() + "/gen3/gen3.xml");
    ASSERT_NE(model, nullptr);

    EXPECT_EQ(model->nq, kGen3NumJoints);
    EXPECT_EQ(model->nu, kGen3NumJoints);
}

// ── Load insertion_scene.xml: the model the sim runner actually steps ────────
// The scene <include>s gen3.xml, so a joint or actuator guard checked here
// covers the vendored file too, and additionally catches a scene-level override
// of a property that only gen3.xml sets today.

TEST(InsertionScene, JointRangesCoverSafetyBounds)
{
    const ModelPtr model = load(modelsDir() + "/gen3/insertion_scene.xml");
    ASSERT_NE(model, nullptr);

    // Single source of truth: the limits the SafetyFilter actually enforces.
    const SafetyBounds bounds;

    for (const LimitedJoint& j : kLimitedJoints) {
        const int id = mj_name2id(model.get(), mjOBJ_JOINT, j.name);
        ASSERT_GE(id, 0) << "joint " << j.name << " not found in the model";
        ASSERT_TRUE(model->jnt_limited[id]) << j.name << " must carry a range";

        // Superset, not equality: the XML range is a backstop for a SafetyFilter
        // bug and must never be the binding constraint.
        EXPECT_LE(model->jnt_range[2 * id],     bounds.joint_pos_min[j.bounds_index])
            << j.name << " lower range is inside the SafetyBounds limit";
        EXPECT_GE(model->jnt_range[2 * id + 1], bounds.joint_pos_max[j.bounds_index])
            << j.name << " upper range is inside the SafetyBounds limit";
    }
}

TEST(InsertionScene, ContinuousJointsAreUnlimited)
{
    const ModelPtr model = load(modelsDir() + "/gen3/insertion_scene.xml");
    ASSERT_NE(model, nullptr);

    for (const char* name : kContinuousJoints) {
        const int id = mj_name2id(model.get(), mjOBJ_JOINT, name);
        ASSERT_GE(id, 0) << "joint " << name << " not found in the model";
        EXPECT_FALSE(model->jnt_limited[id])
            << name << " is continuous in SafetyBounds and must stay unlimited here";
    }
}

TEST(InsertionScene, NoActuatorIsCtrlLimited)
{
    const ModelPtr model = load(modelsDir() + "/gen3/insertion_scene.xml");
    ASSERT_NE(model, nullptr);

    // A ctrlrange would clamp q_send inside MuJoCo. The firmware clamps nothing
    // in low-level servoing, and a clamp would also break commanded-anchored
    // integration, which never re-anchors to q_meas.
    for (int i = 0; i < model->nu; ++i) {
        const char* name = mj_id2name(model.get(), mjOBJ_ACTUATOR, i);
        EXPECT_FALSE(model->actuator_ctrllimited[i])
            << "actuator " << (name ? name : "<unnamed>") << " is ctrl-limited";
    }
}

// ── Also insertion_scene.xml: the timestep, which only the scene sets ───────

TEST(InsertionScene, TimestepIsOneMillisecond)
{
    const ModelPtr model = load(modelsDir() + "/gen3/insertion_scene.xml");
    ASSERT_NE(model, nullptr);

    EXPECT_DOUBLE_EQ(model->opt.timestep, kExpectedTimestepS);

    // The scene only sets the timestep, so this also proves the <include>
    // resolved and that the per-attribute merge left the arm intact.
    EXPECT_EQ(model->nq, kGen3NumJoints);
    EXPECT_EQ(model->opt.integrator, mjINT_IMPLICITFAST);
}
