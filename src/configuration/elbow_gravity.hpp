#pragma once

#include <nlohmann/json.hpp>

#include "irmv/configuration/application_config.hpp"

namespace irmv::configuration::detail {

std::shared_ptr<const ElbowGravity> LoadElbowGravity(
    const nlohmann::json &settings, const RuntimeConfig &runtime,
    nlohmann::json &identity);

}  // namespace irmv::configuration::detail
