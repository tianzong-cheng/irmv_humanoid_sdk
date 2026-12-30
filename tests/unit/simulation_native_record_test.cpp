#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>

#include "native_record.hpp"
#include "support/check.hpp"

int main() {
  using namespace irmv::simulation;
  using Json = nlohmann::json;
  char dir[] = "/tmp/irmv-record-XXXXXX";
  CHECK(mkdtemp(dir));
  const auto path = std::filesystem::path(dir) / "simulation.jsonl";
  const std::string id(32, '1');
  const std::string digest(64, 'a');
  const Json bootstrap{{"run_id", id},
                       {"runtime_id", id},
                       {"config_digest", digest},
                       {"application_digest", digest},
                       {"engine_digest", digest},
                       {"engine_config", Json::object()},
                       {"physics_dt_us", 1000},
                       {"control_dt_us", 2000}};
  NativeRecord record(path, bootstrap);
  NativeRow row;
  std::string state = "Handshake";
  row.coordinator_state = state;
  row.kind = "event_feedback";
  row.feedback.emplace();
  row.feedback->q.count = 1;
  row.feedback->q.values[0] = 1.25;
  row.base_quaternion = A4{1, 0, 0, 0};
  CHECK(record.Offer(row));
  state[0] = 'X';
  row.feedback->q.values[0] = std::numeric_limits<double>::infinity();
  CHECK(record.Offer(row));
  row = {};
  row.kind = "event_frame";
  row.frame.emplace();
  row.frame->identity.control_step = 3;
  row.frame->identity.logical_us = 6001;
  Abort abort;
  CHECK(abort.reason.Assign(std::string_view("a\0b", 3)));
  row.frame->payload = abort;
  CHECK(record.Offer(row));
  CHECK(!record.Close());
  std::ifstream stream(path);
  Json header, first, last, footer;
  CHECK(stream >> header >> first >> last >> footer);
  CHECK(header.at("clock").at("clock_run_id") == id);
  CHECK(first.at("coordinator_state") == "Handshake");
  CHECK(first.at("feedback").at("q") == Json::array({1.25}));
  CHECK(first.at("feedback").at("base_quaternion") ==
        Json::array({1, 0, 0, 0}));
  CHECK(!first.at("feedback").contains("valid"));
  CHECK(last.at("sequence") == 3);
  CHECK(last.at("control_step") == 3);
  CHECK(last.at("logical_us") == 6001);
  CHECK(last.at("frame").at("payload").at("reason") == "610062");
  CHECK(footer.at("offered") == 3);
  CHECK(footer.at("written") == 2);
  CHECK(footer.at("dropped") == 1);
  CHECK(footer.at("write_failures") == 0);
  std::filesystem::remove_all(dir);
}
