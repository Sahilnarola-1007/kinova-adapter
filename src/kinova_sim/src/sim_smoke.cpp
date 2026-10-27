// =============================================================================
// sim_smoke — toolchain proof
// =============================================================================
// Loads the copied Menagerie Gen3 model, reports the three numbers later tasks
// depend on (nq, nu, timestep), steps the model 1000 times and exits 0.
//
// This is NOT the sim runner and contains no control logic: nothing is read
// back, no action is applied, ctrl stays at its reset value. Its only job is to
// prove that MuJoCo 3.15.0 links, that the copied model and its meshes resolve,
// and that stepping is stable enough not to abort. The real cycle order
// (read -> step() -> write -> advance) arrives with MujocoArm.
//
// Model path: argv[1] if given, else the insertion scene from this package's
// INSTALLED share directory, so what this exercises is what a consumer outside
// the workspace gets. That also means the printed timestep is the scene's
// 0.001 s; gen3.xml on its own still loads at MuJoCo's 0.002 s default.
//
// The path must be absolute. Given a relative one, MuJoCo resolves the scene's
// nested <include> against a doubled directory and the load fails;
// get_package_share_directory() returns an absolute path, and a relative
// argv[1] is the caller's risk.
//
// Units: radians, metres, seconds (MuJoCo's angle="radian" compiler setting).
// =============================================================================

#include <mujoco/mujoco.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <cstdio>
#include <exception>
#include <memory>
#include <string>

namespace {

// MuJoCo hands out raw mjModel*/mjData* with their own free functions. Wrapping
// them here keeps the exit paths below free of manual cleanup; the owning class
// that the sim backend needs lives in MujocoArm, not in this throwaway binary.
struct ModelDeleter {
  void operator()(mjModel* m) const noexcept { mj_deleteModel(m); }
};
struct DataDeleter {
  void operator()(mjData* d) const noexcept { mj_deleteData(d); }
};

constexpr int kNumSteps = 1000;

constexpr const char* kSceneRelPath = "/models/gen3/insertion_scene.xml";

}  // namespace

int main(int argc, char** argv) {
  std::string model_path;
  if (argc > 1) {
    model_path = argv[1];
  } else {
    // Throws if the package is not on AMENT_PREFIX_PATH. Caught here because the
    // uncaught form is an opaque abort, and the two fixes are worth naming.
    try {
      model_path = ament_index_cpp::get_package_share_directory("kinova_sim")
                 + kSceneRelPath;
    } catch (const std::exception& e) {
      std::fprintf(stderr,
                   "could not locate the kinova_sim share directory: %s\n"
                   "source the workspace (install/setup.bash) or pass a model "
                   "path as the first argument\n", e.what());
      return 1;
    }
  }

  std::printf("MuJoCo runtime version: %s\n", mj_versionString());
  std::printf("model: %s\n", model_path.c_str());

  // mj_loadXML writes a human-readable reason here; without it a bad meshdir
  // is indistinguishable from a bad path.
  char error[1024] = "";
  std::unique_ptr<mjModel, ModelDeleter> model(
      mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error)));
  if (!model) {
    std::fprintf(stderr, "mj_loadXML failed: %s\n", error);
    return 1;
  }

  std::unique_ptr<mjData, DataDeleter> data(mj_makeData(model.get()));
  if (!data) {
    std::fprintf(stderr, "mj_makeData failed\n");
    return 1;
  }

  // nq/nu are mjtSize (long) as of MuJoCo 3.x, not int — hence the cast.
  std::printf("nq = %lld\n", static_cast<long long>(model->nq));
  std::printf("nu = %lld\n", static_cast<long long>(model->nu));
  std::printf("timestep = %g s\n", model->opt.timestep);

  for (int i = 0; i < kNumSteps; ++i) {
    mj_step(model.get(), data.get());
  }

  std::printf("stepped %d times, sim time = %g s\n", kNumSteps, data->time);
  return 0;
}
