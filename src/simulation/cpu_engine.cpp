#include "cpu_engine.hpp"

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace irmv::simulation {
namespace {
using Json = nlohmann::json;
constexpr std::uint64_t kExperimentUs = 3600000000ULL;

const std::string& Name(const Json& value) {
  const auto& name = value.get_ref<const std::string&>();
  if (name.empty() || name.find('\0') != std::string::npos) {
    throw std::invalid_argument("require nonempty MuJoCo name or path");
  }
  return name;
}

void LoadValues(const Json& values, double* out, std::size_t count) {
  if (!values.is_array() || values.size() != count) {
    throw std::invalid_argument("incorrect initial state dimension");
  }
  for (const auto& value : values) {
    if (!value.is_number() || !std::isfinite(value.get<double>())) {
      throw std::invalid_argument("require finite initial state");
    }
    *out++ = value.get<double>();
  }
}

bool AllZero(const double* values, int count) {
  return std::all_of(values, values + count, [](double x) { return x == 0; });
}

int Sensor(const mjModel& m, int site, mjtSensor kind, int size) {
  int address = -1;
  for (int i = 0; i < m.nsensor; ++i) {
    if (m.sensor_type[i] != kind || m.sensor_objtype[i] != mjOBJ_SITE ||
        m.sensor_objid[i] != site) {
      continue;
    }
    if (address >= 0 || m.sensor_dim[i] != size || m.sensor_cutoff[i] != 0 ||
        m.sensor_refid[i] != -1 || m.sensor_delay[i] != 0 ||
        m.sensor_interval[2 * i] > 0) {
      throw std::invalid_argument("require unique unfiltered world-frame IMU");
    }
    address = m.sensor_adr[i];
  }
  if (address < 0) {
    throw std::invalid_argument(
        "missing IMU orientation, gyro or accelerometer");
  }
  return address;
}
}  // namespace

CpuEngine::CpuEngine(const Json& config) {
  if (mj_version() != mjVERSION_HEADER) {
    throw std::runtime_error("MuJoCo library and header versions differ");
  }
  char error[2048]{};
  const auto& path = Name(config.at("model_path"));
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) {
    throw std::invalid_argument("cannot parse " + path + ": " + error);
  }
  // The weld's reference transform is derived at compile time, not reset time.
  auto* base = mjs_findBody(spec.get(), Name(config.at("base_body")).c_str());
  if (!base) throw std::invalid_argument("missing base body");
  if (config.contains("initial_base_position")) {
    LoadValues(config.at("initial_base_position"), base->pos, 3);
    LoadValues(config.at("initial_base_quaternion"), base->quat, 4);
  }
  model_.reset(mj_compile(spec.get(), nullptr));
  if (!model_) {
    throw std::invalid_argument("cannot compile " + path + ": " +
                                mjs_getError(spec.get()));
  }
  ValidateModel(config);
  // Numerical faults must terminate the run, never silently reset the robot.
  model_->opt.disableflags |= mjDSBL_AUTORESET;
  data_.reset(mj_makeData(model_.get()));
  if (!data_) throw std::runtime_error("cannot allocate MuJoCo data");
  if (config.contains("initial_joint_position")) {
    Joints q;
    LoadValues(config.at("initial_joint_position"), q.values.data(),
               model_->nu);
    for (int i = 0; i < model_->nu; ++i) {
      data_->qpos[mapping_[i].position] = q.values[i];
    }
  }
  if (config.contains("initial_base_velocity")) {
    LoadValues(config.at("initial_base_velocity"), data_->qvel + root_v_, 6);
  }
  mj_forward(model_.get(), data_.get());
  CheckState(0);
}

void CpuEngine::ValidateModel(const Json& config) {
  const auto& m = *model_;
  const auto find = [&](mjtObj type, const Json& value) {
    const auto& name = Name(value);
    const int id = mj_name2id(&m, type, name.c_str());
    if (id < 0) throw std::invalid_argument("missing model name: " + name);
    return id;
  };
  const auto& joints = config.at("joint_names");
  const auto& actuators = config.at("actuator_names");
  if (!joints.is_array() || !actuators.is_array() || joints.empty() ||
      joints.size() > kMaxJoints || joints.size() != actuators.size() ||
      static_cast<mjtSize>(joints.size()) != m.nu || m.nv != m.nu + 6) {
    throw std::invalid_argument("require complete non-base DOF mapping");
  }
  if (m.opt.disableflags & (mjDSBL_CONSTRAINT | mjDSBL_EQUALITY |
                            mjDSBL_ACTUATION | mjDSBL_SENSOR)) {
    throw std::invalid_argument("support, motors and sensors must be enabled");
  }
  const int base = find(mjOBJ_BODY, config.at("base_body"));
  const int root = m.body_jntadr[base];
  if (m.body_parentid[base] != 0 || m.body_jntnum[base] != 1 || root < 0 ||
      m.jnt_type[root] != mjJNT_FREE) {
    throw std::invalid_argument(
        "base must have a free joint attached to world");
  }
  root_q_ = m.jnt_qposadr[root];
  root_v_ = m.jnt_dofadr[root];
  weld_ = find(mjOBJ_EQUALITY, config.at("weld_name"));
  if (m.neq != 1 || m.eq_type[weld_] != mjEQ_WELD ||
      m.eq_objtype[weld_] != mjOBJ_BODY || m.eq_obj1id[weld_] != base ||
      m.eq_obj2id[weld_] != 0 || !m.eq_active0[weld_]) {
    throw std::invalid_argument("require one active base-to-world weld");
  }
  const int body = config.contains("imu_body")
                       ? find(mjOBJ_BODY, config.at("imu_body"))
                       : base;
  int ancestor = body;
  while (ancestor != 0 && ancestor != base)
    ancestor = m.body_parentid[ancestor];
  const int site = find(mjOBJ_SITE, config.at("imu_site"));
  if (ancestor != base || m.site_bodyid[site] != body ||
      !AllZero(m.site_pos + 3 * site, 3) || m.site_quat[4 * site] != 1 ||
      !AllZero(m.site_quat + 4 * site + 1, 3)) {
    throw std::invalid_argument("IMU must use declared link axes and origin");
  }
  orientation_ = Sensor(m, site, mjSENS_FRAMEQUAT, 4);
  gyro_ = Sensor(m, site, mjSENS_GYRO, 3);
  accelerometer_ = Sensor(m, site, mjSENS_ACCELEROMETER, 3);

  // With nv == nu + 6, distinct hinges cover every DOF except the free base.
  std::array<bool, kMaxJoints + 6> mapped{};
  for (int i = 0; i < m.nu; ++i) {
    const int j = find(mjOBJ_JOINT, joints[i]);
    const int a = find(mjOBJ_ACTUATOR, actuators[i]);
    const int v = m.jnt_dofadr[j];
    const unsigned group = m.actuator_group[a];
    if (mapped[v] || m.jnt_type[j] != mjJNT_HINGE || m.jnt_stiffness[j] != 0 ||
        !AllZero(m.jnt_stiffnesspoly + mjNPOLY * j, mjNPOLY) ||
        m.dof_damping[v] != 0 ||
        !AllZero(m.dof_dampingpoly + mjNPOLY * v, mjNPOLY) ||
        m.jnt_actfrclimited[j] || m.actuator_trntype[a] != mjTRN_JOINT ||
        m.actuator_trnid[2 * a] != j || m.actuator_gear[6 * a] != 1 ||
        !AllZero(m.actuator_gear + 6 * a + 1, 5) ||
        m.actuator_dyntype[a] != mjDYN_NONE ||
        m.actuator_gaintype[a] != mjGAIN_FIXED ||
        m.actuator_gainprm[mjNGAIN * a] != 1 ||
        m.actuator_biastype[a] != mjBIAS_NONE || m.actuator_ctrllimited[a] ||
        m.actuator_forcelimited[a] || m.actuator_delay[a] != 0 ||
        m.actuator_damping[a] != 0 || m.actuator_plugin[a] != -1 ||
        !AllZero(m.actuator_dampingpoly + mjNPOLY * a, mjNPOLY) ||
        (group < 31 && (m.opt.disableactuator & (1U << group)))) {
      throw std::invalid_argument(
          "require distinct unlimited unit torque motors");
    }
    mapped[v] = true;
    mapping_[i] = {m.jnt_qposadr[j], v, a};
  }
  const double us = m.opt.timestep * 1e6;
  if (!std::isfinite(us) || std::abs(us - std::round(us)) > 1e-8 ||
      std::round(us) < 1000 || std::round(us) > kExperimentUs) {
    throw std::invalid_argument(
        "require integer timestep in [1000,3600000000] us");
  }
  dt_us_ = static_cast<std::uint64_t>(std::round(us));
}

void CpuEngine::CheckState(double expected_time) const {
  const auto& d = *data_;
  const auto& m = *model_;
  for (int i = 0; i < mjNWARNING; ++i) {
    if (d.warning[i].number) {
      throw std::runtime_error(mju_warningText(i, d.warning[i].lastinfo));
    }
  }
  if (!std::isfinite(d.time) || d.time != expected_time) {
    throw std::runtime_error(
        "MuJoCo time differs from completed physics steps");
  }
  const auto finite = [](double x) { return std::isfinite(x); };
  if (!std::all_of(d.qpos, d.qpos + m.nq, finite) ||
      !std::all_of(d.qvel, d.qvel + m.nv, finite) ||
      !std::all_of(d.qacc, d.qacc + m.nv, finite) ||
      !std::all_of(d.qfrc_actuator, d.qfrc_actuator + m.nv, finite) ||
      !std::all_of(d.sensordata, d.sensordata + m.nsensordata, finite)) {
    throw std::runtime_error("nonfinite MuJoCo engine state");
  }
}

Feedback CpuEngine::ReadFeedback() {
  CheckState(expected_time_);
  const auto& d = *data_;
  Feedback f;
  f.physics_step = physics_step_;
  f.engine_time_s = d.time;
  f.q.count = f.dq.count = f.tau.count = static_cast<std::uint32_t>(model_->nu);
  for (std::uint32_t i = 0; i < f.q.count; ++i) {
    const auto& joint = mapping_[i];
    f.q.values[i] = d.qpos[joint.position];
    f.dq.values[i] = d.qvel[joint.velocity];
    f.tau.values[i] = d.qfrc_actuator[joint.velocity];
  }
  std::copy_n(d.sensordata + orientation_, 4, f.imu_quaternion.begin());
  std::copy_n(d.sensordata + gyro_, 3, f.imu_angular_velocity.begin());
  std::copy_n(d.sensordata + accelerometer_, 3, f.imu_specific_force.begin());
  std::copy_n(d.qpos + root_q_, 3, f.base_position.begin());
  std::copy_n(d.qvel + root_v_, 6, f.base_velocity.begin());
  f.valid = f.imu_valid = true;
  return f;
}

void CpuEngine::ApplyTorque(const Joints& torque) {
  if (torque.count != model_->nu ||
      std::any_of(torque.values.begin(), torque.values.begin() + torque.count,
                  [](double x) { return mju_isBad(x); })) {
    throw std::invalid_argument("invalid torque dimension or numeric range");
  }
  for (std::uint32_t i = 0; i < torque.count; ++i) {
    data_->ctrl[mapping_[i].actuator] = torque.values[i];
  }
}

void CpuEngine::ClearTorque() { std::fill_n(data_->ctrl, model_->nu, 0.0); }

void CpuEngine::ReleaseBase() { data_->eq_active[weld_] = false; }

Feedback CpuEngine::Step(unsigned substeps) {
  if (substeps == 0 || physics_step_ + substeps > kExperimentUs / dt_us_) {
    throw std::invalid_argument("require positive substeps within one hour");
  }
  for (unsigned i = 0; i < substeps; ++i) {
    mj_step(model_.get(), data_.get());
    const double next = expected_time_ + model_->opt.timestep;
    CheckState(next);
    expected_time_ = next;
    ++physics_step_;
  }
  // mj_step integrates qpos/qvel after evaluating sensors. Refresh all derived
  // quantities once at the endpoint so IMU, forces and joints share a sample.
  mj_forward(model_.get(), data_.get());
  return ReadFeedback();
}

A4 CpuEngine::BaseQuaternion() const {
  A4 result;
  std::copy_n(data_->qpos + root_q_ + 3, 4, result.begin());
  return result;
}

std::vector<double> CpuEngine::VisualQpos() const {
  return {data_->qpos, data_->qpos + model_->nq};
}

}  // namespace irmv::simulation
