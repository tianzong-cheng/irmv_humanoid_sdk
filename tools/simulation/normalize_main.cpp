// Startup-only adapter: authoritative SDK loaders own canonical identities.
#include <cstdint>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>

#include "irmv/configuration/application_config.hpp"

int main(int argc, char** argv) {
  try {
    if (argc < 2 || argc % 2 != 0)
      throw std::runtime_error(
          "usage: simulation_normalize CONFIG [--simulation PATH] [--domain "
          "N]");
    irmv::configuration::ConfigOverrides overrides;
    for (int i = 2; i < argc; i += 2) {
      if (std::string(argv[i]) == "--simulation") {
        overrides.simulation_path = argv[i + 1];
        continue;
      }
      if (std::string(argv[i]) != "--domain")
        throw std::runtime_error(
            "usage: simulation_normalize CONFIG [--simulation PATH] [--domain "
            "N]");
      std::size_t consumed = 0;
      std::uint64_t domain = 0;
      try {
        domain = std::stoull(argv[i + 1], &consumed);
      } catch (const std::exception&) {
        throw std::runtime_error("--domain must be an integer");
      }
      if (consumed != std::string(argv[i + 1]).size() ||
          domain > irmv::configuration::kMaxDdsDomain)
        throw std::runtime_error(
            "--domain must be between 0 and " +
            std::to_string(irmv::configuration::kMaxDdsDomain));
      overrides.dds_domain = static_cast<std::uint32_t>(domain);
    }
    const auto a =
        irmv::configuration::LoadApplicationConfig(argv[1], overrides);
    const auto& c = a.runtime;
    if (!c.simulation) throw std::runtime_error("simulation config required");
    const auto& s = *c.simulation;
    // The engine mapping and initial stance are natively logical. The active
    // policy layout is reported separately so SDK evidence is never evaluated
    // against engine names, or the reverse.
    const auto& logical_names =
        c.logical_joint_names.empty() ? c.joint_names : c.logical_joint_names;
    nlohmann::json joints = nlohmann::json::array();
    nlohmann::json actuators = nlohmann::json::array();
    nlohmann::json q = nlohmann::json::array();
    nlohmann::json active_torque_limits = nlohmann::json::array();
    for (std::size_t i = 0; i < logical_names.size(); ++i) {
      joints.push_back(s.joint_mapping[i].joint);
      actuators.push_back(s.joint_mapping[i].actuator);
      q.push_back(s.initial_joint_position[i]);
    }
    for (std::size_t i = 0; i < c.joint_count(); ++i) {
      active_torque_limits.push_back(c.torque_limits[i]);
    }
    nlohmann::json out = {
        {"config_digest", c.config_id},
        {"application_digest", a.application_config_id},
        {"engine", s.engine},
        {"engine_digest", s.engine_sha256},
        {"physics_dt_us", s.physics_dt_us},
        {"control_dt_us", c.control_period_us},
        {"startup_timeout_us", s.host_startup_timeout_us},
        {"phase_timeout_us", s.host_phase_timeout_us},
        {"socket_directory", s.socket_directory.string()},
        {"asset_digest", s.asset_sha256},
        {"policy_path", a.policy.model_path.string()},
        {"sdk_layout",
         {{"active_joint_names", c.joint_names},
          {"active_torque_limits", active_torque_limits}}},
        {"engine_config",
         {{"model_path", s.model_path.string()},
          {"joint_names", joints},
          {"actuator_names", actuators},
          {"base_body", s.base_body},
          {"imu_site", s.imu_site},
          {"weld_name", s.weld_name},
          {"initial_base_position", s.initial_base_position},
          {"initial_base_quaternion", s.initial_base_quaternion},
          {"initial_joint_position", q}}}};
    std::cout << out.dump() << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
