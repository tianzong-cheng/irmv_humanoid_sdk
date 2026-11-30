#pragma once

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace irmv::test {

using Json = nlohmann::json;

// The two-axis demonstration model and instance every configuration test
// starts from. They carry no hardware facts: a test that needs a real wiring
// table builds its own instance.
inline Json DefaultModel() {
  return Json::parse(R"({
    "schema_version": 1,
    "model_id": "irmv-fake-demo",
    "revision": "1",
    "units": {"position": "rad", "velocity": "rad_s", "torque": "Nm"},
    "joints": [
      {"name": "test_left", "position_min": -2, "position_max": 2,
       "velocity_limit": 10, "torque_limit": 20},
      {"name": "test_right", "position_min": -2, "position_max": 2,
       "velocity_limit": 10, "torque_limit": 20}
    ]
  })");
}

inline Json DefaultInstance() {
  return Json::parse(R"({
    "schema_version": 1,
    "robot_model": "model.json",
    "backend": "fake"
  })");
}

// Writes one run with the instance, model and optional simulation document it
// references into a private directory, so every case owns its own files and no
// sibling can leak between cases.
class TemporaryLayers {
 public:
  explicit TemporaryLayers(std::string_view run,
                           Json instance = DefaultInstance(),
                           Json model = DefaultModel(),
                           std::optional<Json> simulation = std::nullopt) {
    Create();
    WriteText(run);
    WriteLayers(std::move(instance), std::move(model), std::move(simulation));
  }

  explicit TemporaryLayers(const Json &run, Json instance, Json model,
                           std::optional<Json> simulation = std::nullopt)
      : TemporaryLayers(std::string_view(run.dump(2)), std::move(instance),
                        std::move(model), std::move(simulation)) {}

  ~TemporaryLayers() {
    std::error_code ignored;
    std::filesystem::remove_all(directory_, ignored);
  }

  const std::filesystem::path &path() const { return run_; }
  const std::filesystem::path &directory() const { return directory_; }

 private:
  void Create() {
    auto pattern =
        (std::filesystem::temp_directory_path() / "irmv-config-layers-XXXXXX")
            .string();
    if (!::mkdtemp(pattern.data())) {
      throw std::runtime_error("could not create a test config directory");
    }
    directory_ = pattern;
  }

  void WriteText(std::string_view contents) {
    run_ = directory_ / "run.json";
    std::ofstream output(run_);
    output << contents;
    if (!output) throw std::runtime_error("could not write test run");
  }

  void WriteLayers(Json instance, Json model, std::optional<Json> simulation) {
    if (simulation) {
      instance["simulation"] = "simulation.json";
      Write("simulation.json", *simulation);
    }
    Write("model.json", model);
    Write("instance.json", instance);
  }

  void Write(const std::string &name, const Json &document) {
    std::ofstream output(directory_ / name);
    output << document.dump(2);
    if (!output) throw std::runtime_error("could not write test robot layer");
  }

  std::filesystem::path directory_;
  std::filesystem::path run_;
};

}  // namespace irmv::test
