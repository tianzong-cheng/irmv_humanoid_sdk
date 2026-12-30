#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <nlohmann/json_fwd.hpp>
#include <vector>

#include "irmv/simulation/protocol.hpp"

namespace irmv::simulation {

// Single-owner physics worker. No model or data pointers escape the engine.
class CpuEngine {
 public:
  explicit CpuEngine(const nlohmann::json& engine_config);
  std::uint64_t PhysicsDtUs() const { return dt_us_; }
  Feedback ReadFeedback();
  void ApplyTorque(const Joints& torque);
  void ClearTorque();
  void ReleaseBase();
  Feedback Step(unsigned substeps);
  A4 BaseQuaternion() const;
  std::vector<double> VisualQpos() const;

 private:
  struct Mapping {
    int position;
    int velocity;
    int actuator;
  };
  void ValidateModel(const nlohmann::json& config);
  void CheckState(double expected_time) const;

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr,
                                                             mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr,
                                                          mj_deleteData};
  std::array<Mapping, kMaxJoints> mapping_{};
  int root_q_{}, root_v_{}, weld_{};
  int orientation_{}, gyro_{}, accelerometer_{};
  std::uint64_t dt_us_{}, physics_step_{};
  double expected_time_{};
};

}  // namespace irmv::simulation
