#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>

#include "cpu_engine.hpp"
#include "support/check.hpp"

namespace {
template <class F>
bool Rejected(F action) {
  try {
    action();
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}
}  // namespace

int main() {
  using namespace irmv::simulation;
  nlohmann::json config = {
      {"model_path", "tests/support/simulation/free_base.xml"},
      {"base_body", "base"},
      {"weld_name", "support"},
      {"imu_site", "imu"},
      {"joint_names", {"joint"}},
      {"actuator_names", {"torque"}},
      {"initial_base_position", {1, 2, 3}},
      {"initial_base_quaternion", {0, 0, 0, 1}},
      {"initial_joint_position", {0.2}}};
  CpuEngine engine(config);
  const auto start = engine.ReadFeedback();
  CHECK(start.valid && start.imu_valid && start.physics_step == 0);
  CHECK(engine.PhysicsDtUs() == 1000);
  CHECK(start.q.count == 1 && start.q.values[0] == 0.2);
  CHECK(start.base_position == A3({1, 2, 3}));
  CHECK(engine.BaseQuaternion() == A4({0, 0, 0, 1}));
  CHECK(std::abs(start.imu_quaternion[3]) > 0.999);
  const auto held = engine.Step(100);
  CHECK(std::abs(held.base_position[2] - 3) < 1e-4);
  CHECK(std::abs(held.imu_specific_force[2] - 9.81) < 1e-4);
  CHECK(Rejected([&] { engine.Step(0); }));
  CHECK(Rejected([&] { engine.Step(3600000); }));
  engine.ReleaseBase();
  engine.ApplyTorque(Joints{1, {0.03}});
  CHECK(Rejected([&] { engine.ApplyTorque({}); }));
  CHECK(Rejected([&] {
    engine.ApplyTorque(Joints{1, {std::numeric_limits<double>::quiet_NaN()}});
  }));
  const auto driven = engine.Step(10);
  CHECK(driven.physics_step == 110);
  CHECK(std::abs(driven.engine_time_s - 0.11) < 1e-12);
  CHECK(driven.tau.values[0] == 0.03 && driven.dq.values[0] > 0);
  CHECK(driven.q.values[0] > 0.2);
  CHECK(engine.VisualQpos().back() == driven.q.values[0]);
  CHECK(driven.imu_angular_velocity[2] < 0);
  CHECK(std::abs(driven.imu_angular_velocity[2] - driven.base_velocity[5]) <
        1e-12);
  CHECK(std::abs(driven.imu_specific_force[2]) < 1e-8);
  engine.ClearTorque();
  CHECK(engine.Step(1).tau.values[0] == 0);
  const auto falling = engine.Step(100);
  CHECK(falling.tau.values[0] == 0 && falling.base_position[2] < 2.95);
  CHECK(std::abs(falling.dq.values[0] - driven.dq.values[0]) < 1e-10);

  config["initial_base_velocity"] = {0, 0, 0, 0, 0, 0.4};
  CHECK(CpuEngine(config).ReadFeedback().imu_angular_velocity[2] == 0.4);
  config["imu_body"] = "rotor";
  CHECK(Rejected([&] { CpuEngine invalid(config); }));
  config["imu_body"] = "base";
  config["joint_names"] = {"root"};
  CHECK(Rejected([&] { CpuEngine invalid(config); }));
  return 0;
}
