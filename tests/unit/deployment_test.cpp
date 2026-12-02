// The deployment contract of a policy ONNX: the two fixture documents that must
// parse, the joint mappings they must produce, and the mutations that must be
// refused with the JSON field path of the offending value.
//
// The fixtures are files, not strings, so the offline export test of the
// training side can validate the very same documents against the same schema.
#include "irmv/policy/deployment.hpp"

#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
#include <vector>

#include "irmv/configuration/sha256.hpp"
#include "support/check.hpp"

namespace {

using json = nlohmann::json;

using irmv::policy::ActionStage;
using irmv::policy::DeploymentContract;
using irmv::policy::DeploymentError;
using irmv::policy::JointMapping;
using irmv::policy::LastActionStage;
using irmv::policy::NormalizerLocation;
using irmv::policy::ObservationTermKind;
using irmv::policy::SourceContract;

constexpr const char *kTwoAxisPath =
    "tests/support/deployment/valid_two_axis.json";
constexpr const char *kThreeOrdersPath =
    "tests/support/deployment/valid_three_orders.json";

// The deployment joint tables the fixtures are resolved against. They are not
// the fixtures' vectors: the names are what the mapping is checked on, and the
// table order is deliberately different from every model list.
const std::vector<std::string> kRobotTwo = {"right", "left", "spare"};
const std::vector<std::string> kRobotThree = {"ankle_pitch", "knee",
                                              "hip_pitch", "hip_roll"};
// Same table without one of the model's joints.
const std::vector<std::string> kRobotTwoIncomplete = {"right", "spare"};

// One inclusive clip range. It is built field by field on purpose: a JSON
// initializer list of two strings would be read as an object instead.
json ClipRange(double min, double max) {
  json range = json::object();
  range["min"] = min;
  range["max"] = max;
  return range;
}

std::string ReadFile(const std::string &path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    std::cerr << "cannot open fixture " << path << '\n';
    return {};
  }
  std::ostringstream contents;
  contents << file.rdbuf();
  return contents.str();
}

// Replaces the first occurrence of `from`. It is how the non-finite and
// truncated cases are built: the document stays a real document, and only the
// one token under test changes.
std::string ReplaceFirst(std::string text, const std::string &from,
                         const std::string &to) {
  const std::size_t position = text.find(from);
  if (position == std::string::npos) {
    std::cerr << "fixture does not contain " << from << '\n';
    return {};
  }
  return text.replace(position, from.size(), to);
}

// True when the document is refused with exactly `path`. The parameter is the
// JSON field path of the first violation, not a substring of it.
bool RefusedAt(const std::string &text, const std::string &path,
               const std::string &note) {
  try {
    const DeploymentContract contract = irmv::policy::ParseDeployment(text);
    (void)contract;
  } catch (const DeploymentError &error) {
    if (error.field_path() != path) {
      std::cerr << note << ": expected field path \"" << path << "\", got \""
                << error.field_path() << "\" (" << error.what() << ")\n";
      return false;
    }
    return true;
  }
  std::cerr << note << ": expected a DeploymentError\n";
  return false;
}

bool RefusedToMap(const DeploymentContract &contract,
                  const std::vector<std::string> &robot_joints,
                  const std::string &path, const std::string &note) {
  try {
    const JointMapping mapping =
        irmv::policy::BuildJointMapping(contract, robot_joints);
    (void)mapping;
  } catch (const DeploymentError &error) {
    if (error.field_path() != path) {
      std::cerr << note << ": expected field path \"" << path << "\", got \""
                << error.field_path() << "\" (" << error.what() << ")\n";
      return false;
    }
    return true;
  }
  std::cerr << note << ": expected a DeploymentError\n";
  return false;
}

// A directory that removes itself, so the artifact tests need no fixture and
// leave nothing behind in a failed run.
class TemporaryDirectory {
 public:
  TemporaryDirectory() {
    static unsigned long counter = 0;
    std::filesystem::path candidate;
    do {
      candidate = std::filesystem::temp_directory_path() /
                  ("irmv-deployment-" + std::to_string(::getpid()) + "-" +
                   std::to_string(counter++));
    } while (std::filesystem::exists(candidate));
    std::filesystem::create_directories(candidate);
    path_ = candidate;
  }
  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path_, error);
  }
  const std::filesystem::path &path() const { return path_; }

 private:
  std::filesystem::path path_;
};

bool WriteFile(const std::filesystem::path &path, const std::string &content) {
  std::error_code error;
  std::filesystem::create_directories(path.parent_path(), error);
  if (error) {
    std::cerr << "cannot create " << path.parent_path() << ": "
              << error.message() << '\n';
    return false;
  }
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file.write(content.data(), static_cast<std::streamsize>(content.size()));
  return static_cast<bool>(file);
}

bool VerifyAccepted(const SourceContract &source,
                    const std::filesystem::path &root,
                    const std::string &note) {
  try {
    irmv::policy::VerifyRealPolicyArtifacts(source, root);
  } catch (const DeploymentError &error) {
    std::cerr << note << ": expected acceptance, got " << error.what() << '\n';
    return false;
  }
  return true;
}

bool VerifyRefusedAt(const SourceContract &source,
                     const std::filesystem::path &root, const std::string &path,
                     const std::string &note) {
  try {
    irmv::policy::VerifyRealPolicyArtifacts(source, root);
  } catch (const DeploymentError &error) {
    if (error.field_path() != path) {
      std::cerr << note << ": expected field path \"" << path << "\", got \""
                << error.field_path() << "\" (" << error.what() << ")\n";
      return false;
    }
    return true;
  }
  std::cerr << note << ": expected a DeploymentError\n";
  return false;
}

bool VerifyRefusedMessage(const SourceContract &source,
                          const std::filesystem::path &root,
                          const std::string &path, const std::string &fragment,
                          const std::string &note) {
  try {
    irmv::policy::VerifyRealPolicyArtifacts(source, root);
  } catch (const DeploymentError &error) {
    if (error.field_path() != path ||
        std::string(error.what()).find(fragment) == std::string::npos) {
      std::cerr << note << ": expected field path \"" << path
                << "\" and message containing \"" << fragment << "\", got \""
                << error.field_path() << "\" (" << error.what() << ")\n";
      return false;
    }
    return true;
  }
  std::cerr << note << ": expected a DeploymentError\n";
  return false;
}

}  // namespace

int main() {
  const std::string two_axis_text = ReadFile(kTwoAxisPath);
  const std::string three_orders_text = ReadFile(kThreeOrdersPath);
  CHECK(!two_axis_text.empty());
  CHECK(!three_orders_text.empty());

  // -------------------------------------------------------------------------
  // The minimal two-joint document: every array aligned with its joint list,
  // both clip layers absent and the pure feed-forward gains of one joint.
  // -------------------------------------------------------------------------
  const DeploymentContract two_axis =
      irmv::policy::ParseDeployment(two_axis_text);
  CHECK(two_axis.schema_version == 1);
  CHECK(two_axis.policy_type == "joint_position");
  CHECK(two_axis.input.name == "obs");
  CHECK(two_axis.input.dimension == 15);
  CHECK(two_axis.output.name == "actions");
  CHECK(two_axis.output.dimension == 2);
  CHECK(two_axis.policy_period_us == 20000);

  CHECK(two_axis.action.joints == std::vector<std::string>({"left", "right"}));
  CHECK(two_axis.action.source_joints ==
        std::vector<std::string>({"left_joint", "right_joint"}));
  CHECK(two_axis.action.default_q == std::vector<double>({0.1, -0.2}));
  CHECK(two_axis.action.default_dq == std::vector<double>({0.0, 0.0}));
  // A zero kp/kd pair is legal: a feed-forward command carries no PD term.
  CHECK(two_axis.action.kp == std::vector<double>({0.0, 100.0}));
  CHECK(two_axis.action.kd == std::vector<double>({0.0, 6.0}));
  CHECK(two_axis.action.scale == std::vector<double>({0.5, 0.5}));
  CHECK(two_axis.action.offset == std::vector<double>({0.1, -0.2}));
  CHECK(!two_axis.action.wrapper_clip);
  CHECK(!two_axis.action.term_clip);
  CHECK(two_axis.action.wrapper_clip_ranges.empty());
  CHECK(two_axis.action.order.size() == 4);
  CHECK(two_axis.action.order[0] == ActionStage::WrapperClip);
  CHECK(two_axis.action.order[1] == ActionStage::Scale);
  CHECK(two_axis.action.order[2] == ActionStage::Offset);
  CHECK(two_axis.action.order[3] == ActionStage::TermClip);
  CHECK(two_axis.action.last_action_stage == LastActionStage::Raw);
  CHECK(two_axis.action.last_action_initial == std::vector<double>({0.0, 0.0}));

  CHECK(two_axis.observation.dimension == 15);
  CHECK(two_axis.observation.terms.size() == 6);
  CHECK(two_axis.observation.terms[0].kind == ObservationTermKind::Command);
  CHECK(two_axis.observation.terms[0].dimension == 3);
  CHECK(two_axis.observation.terms[0].unit == "m/s,m/s,rad/s");
  CHECK(two_axis.observation.terms[0].frame == "body");
  CHECK(!two_axis.observation.terms[0].scaled);
  CHECK(!two_axis.observation.terms[0].clipped);
  CHECK(two_axis.observation.terms[0].history_length == 0);
  CHECK(two_axis.observation.terms[1].kind ==
        ObservationTermKind::ProjectedGravity);
  CHECK(two_axis.observation.terms[1].unit == "1");
  CHECK(two_axis.observation.terms[1].frame == "body");
  CHECK(two_axis.observation.terms[2].kind ==
        ObservationTermKind::BaseAngularVelocity);
  CHECK(two_axis.observation.terms[2].unit == "rad/s");
  CHECK(two_axis.observation.terms[3].kind ==
        ObservationTermKind::JointPosition);
  CHECK(two_axis.observation.terms[3].dimension == 2);
  CHECK(two_axis.observation.terms[4].kind ==
        ObservationTermKind::JointVelocity);
  CHECK(two_axis.observation.terms[4].frame == "joint");
  CHECK(two_axis.observation.terms[5].kind == ObservationTermKind::LastAction);
  CHECK(two_axis.observation.terms[5].unit == "1");
  CHECK(two_axis.observation.terms[5].frame == "none");

  // The position and the velocity list are their own order, and neither is the
  // action's: the mapping proves the three are resolved independently.
  CHECK(two_axis.observation.joint_pos_rel.term == "joint_pos_rel");
  CHECK(two_axis.observation.joint_pos_rel.unit == "rad");
  CHECK(two_axis.observation.joint_pos_rel.joints ==
        std::vector<std::string>({"right", "left"}));
  CHECK(two_axis.observation.joint_pos_rel.reference ==
        std::vector<double>({-0.2, 0.1}));
  CHECK(two_axis.observation.joint_vel_rel.unit == "rad/s");
  CHECK(two_axis.observation.joint_vel_rel.joints ==
        std::vector<std::string>({"left", "right"}));
  CHECK(two_axis.observation.joint_vel_rel.reference ==
        std::vector<double>({0.0, 0.0}));

  CHECK(!two_axis.normalizer.enabled);
  CHECK(!two_axis.normalizer.embedded);
  CHECK(two_axis.normalizer.location == NormalizerLocation::None);
  CHECK(two_axis.normalizer.algorithm.empty());
  CHECK(two_axis.normalizer.mean.empty());

  CHECK(two_axis.source.checkpoint_file.has_value());
  CHECK(*two_axis.source.checkpoint_file == "model_2999.pt");
  CHECK(two_axis.source.checkpoint_sha256.has_value());
  CHECK(two_axis.source.checkpoint_sha256->size() == 64);
  CHECK(two_axis.source.missing.empty());
  CHECK(two_axis.source.software.size() == 5);

  // A Real policy must prove the training inputs it claims: the checkpoint and
  // environment configuration are required, the agent configuration only when
  // claimed, and every claimed file must be a regular file below the deployment
  // configuration directory whose streamed SHA-256 matches.
  const TemporaryDirectory artifact_directory;
  const std::filesystem::path &artifact_root = artifact_directory.path();
  SourceContract artifact_source = two_axis.source;
  const std::string checkpoint_content(200000, 'c');
  const std::string env_content = "env: {}\n";
  const std::string agent_content = "agent: {}\n";
  artifact_source.checkpoint_sha256 =
      irmv::configuration::Sha256(checkpoint_content);
  artifact_source.env_config_sha256 = irmv::configuration::Sha256(env_content);
  artifact_source.agent_config_sha256 =
      irmv::configuration::Sha256(agent_content);

  const std::filesystem::path checkpoint_path =
      artifact_root / *artifact_source.checkpoint_file;
  const std::filesystem::path env_path =
      artifact_root / *artifact_source.env_config_file;
  const std::filesystem::path agent_path =
      artifact_root / *artifact_source.agent_config_file;
  const auto write_artifacts = [&]() {
    return WriteFile(checkpoint_path, checkpoint_content) &&
           WriteFile(env_path, env_content) &&
           WriteFile(agent_path, agent_content);
  };
  CHECK(write_artifacts());

  // The streaming implementation is the same hash as the one-shot form, which
  // is what lets a file larger than one buffer be verified without loading it.
  CHECK(irmv::configuration::Sha256("abc") ==
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  irmv::configuration::Sha256Hasher streamed;
  streamed.Update("a");
  streamed.Update("bc");
  CHECK(streamed.Final() == irmv::configuration::Sha256("abc"));

  // A partial block followed by input large enough to require bulk transforms
  // must resume bulk processing after completing that one pending block.
  irmv::configuration::Sha256Hasher resumed;
  const std::string first_part = "partial";
  const std::string bulk(1000, 'z');
  resumed.Update(first_part);
  resumed.Update(bulk);
  CHECK(resumed.Final() == irmv::configuration::Sha256(first_part + bulk));

  CHECK(VerifyAccepted(artifact_source, artifact_root, "complete artifacts"));

  // An unclaimed agent configuration is legal; claiming one requires both
  // halves of the pair and then verifies the file.
  SourceContract no_agent = artifact_source;
  no_agent.agent_config_file.reset();
  no_agent.agent_config_sha256.reset();
  CHECK(VerifyAccepted(no_agent, artifact_root, "no agent configuration"));

  SourceContract agent_file_only = artifact_source;
  agent_file_only.agent_config_sha256.reset();
  CHECK(VerifyRefusedAt(agent_file_only, artifact_root,
                        "source.agent_config_sha256",
                        "agent file without digest"));

  SourceContract agent_digest_only = artifact_source;
  agent_digest_only.agent_config_file.reset();
  CHECK(VerifyRefusedAt(agent_digest_only, artifact_root,
                        "source.agent_config_file",
                        "agent digest without file"));

  SourceContract no_checkpoint_digest = artifact_source;
  no_checkpoint_digest.checkpoint_sha256.reset();
  CHECK(VerifyRefusedAt(no_checkpoint_digest, artifact_root,
                        "source.checkpoint_sha256",
                        "missing checkpoint digest"));

  SourceContract no_checkpoint_file = artifact_source;
  no_checkpoint_file.checkpoint_file.reset();
  CHECK(VerifyRefusedAt(no_checkpoint_file, artifact_root,
                        "source.checkpoint_file", "missing checkpoint path"));

  SourceContract no_environment_digest = artifact_source;
  no_environment_digest.env_config_sha256.reset();
  CHECK(VerifyRefusedAt(no_environment_digest, artifact_root,
                        "source.env_config_sha256",
                        "missing environment digest"));

  SourceContract no_training_repo = artifact_source;
  no_training_repo.training_repo.reset();
  CHECK(VerifyRefusedAt(no_training_repo, artifact_root, "source.training_repo",
                        "missing training repository"));

  SourceContract no_training_commit = artifact_source;
  no_training_commit.training_commit.reset();
  CHECK(VerifyRefusedAt(no_training_commit, artifact_root,
                        "source.training_commit", "missing training commit"));

  SourceContract short_training_commit = artifact_source;
  short_training_commit.training_commit = "deadbeef";
  CHECK(VerifyRefusedAt(short_training_commit, artifact_root,
                        "source.training_commit", "short training commit"));

  // Missing and empty files are refused by the field that names the file.
  CHECK(std::filesystem::remove(checkpoint_path));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.checkpoint_file", "missing checkpoint file"));
  CHECK(WriteFile(checkpoint_path, checkpoint_content));

  CHECK(WriteFile(checkpoint_path, ""));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.checkpoint_file", "empty checkpoint file"));
  CHECK(WriteFile(checkpoint_path, checkpoint_content));

  CHECK(std::filesystem::remove(env_path));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.env_config_file", "missing environment file"));
  CHECK(WriteFile(env_path, env_content));

  CHECK(std::filesystem::remove(agent_path));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.agent_config_file", "missing agent file"));
  CHECK(WriteFile(agent_path, agent_content));

  // A digest mismatch is attributed to the digest field, never to the file.
  CHECK(WriteFile(checkpoint_path, checkpoint_content + "changed"));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.checkpoint_sha256",
                        "checkpoint digest mismatch"));
  CHECK(WriteFile(checkpoint_path, checkpoint_content));

  CHECK(WriteFile(env_path, env_content + "changed"));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.env_config_sha256",
                        "environment digest mismatch"));
  CHECK(WriteFile(env_path, env_content));

  CHECK(WriteFile(agent_path, agent_content + "changed"));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.agent_config_sha256", "agent digest mismatch"));
  CHECK(WriteFile(agent_path, agent_content));

  // A path that lexically escapes the run directory is refused before any file
  // is opened, whether it climbs with `..` or is absolute.
  SourceContract escaping = artifact_source;
  escaping.checkpoint_file = "../escape.pt";
  CHECK(VerifyRefusedAt(escaping, artifact_root, "source.checkpoint_file",
                        "parent path escape"));

  SourceContract nested_escape = artifact_source;
  nested_escape.checkpoint_file = "params/../../escape.pt";
  CHECK(VerifyRefusedAt(nested_escape, artifact_root, "source.checkpoint_file",
                        "nested path escape"));

  SourceContract absolute = artifact_source;
  absolute.checkpoint_file = checkpoint_path.string();
  CHECK(VerifyRefusedAt(absolute, artifact_root, "source.checkpoint_file",
                        "absolute artifact path"));

  // A path whose terminal component is `/` or `/.` names a directory as
  // written. It is refused lexically instead of being normalized into the
  // file it happens to contain.
  const auto suffix_refused = [&](const std::string &path,
                                  const std::string &note) {
    SourceContract suffix = artifact_source;
    suffix.checkpoint_file = path;
    return VerifyRefusedMessage(suffix, artifact_root, "source.checkpoint_file",
                                "must not end with", note);
  };
  CHECK(suffix_refused("model_2999.pt/", "trailing slash"));
  CHECK(suffix_refused("model_2999.pt/.", "trailing slash dot"));
  CHECK(suffix_refused(".", "current directory"));
  CHECK(suffix_refused("./", "current directory slash"));
  CHECK(suffix_refused("params/env.yaml/.", "nested trailing slash dot"));

  SourceContract internal_current = artifact_source;
  internal_current.checkpoint_file = "./model_2999.pt";
  CHECK(VerifyAccepted(internal_current, artifact_root,
                       "leading current-directory component"));

  // An intermediate directory symbolic link is refused by RESOLVE_NO_SYMLINKS,
  // even when its target is outside the run directory.
  SourceContract directory_escape = artifact_source;
  directory_escape.checkpoint_file = "escaped/checkpoint.pt";
  std::error_code directory_error;
  std::filesystem::create_directory_symlink(
      std::filesystem::temp_directory_path(), artifact_root / "escaped",
      directory_error);
  CHECK(!directory_error);
  CHECK(VerifyRefusedAt(directory_escape, artifact_root,
                        "source.checkpoint_file",
                        "symlinked directory escape"));
  CHECK(std::filesystem::remove(artifact_root / "escaped"));

  // A symbolic link is refused even when it points at a regular file inside the
  // run directory, and even when the link would resolve outside it.
  CHECK(std::filesystem::remove(checkpoint_path));
  std::error_code link_error;
  std::filesystem::create_symlink(env_path, checkpoint_path, link_error);
  CHECK(!link_error);
  CHECK(std::filesystem::is_symlink(checkpoint_path));
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.checkpoint_file",
                        "symlink inside run directory"));
  CHECK(std::filesystem::remove(checkpoint_path));
  CHECK(WriteFile(checkpoint_path, checkpoint_content));

  // A FIFO is not a regular file; O_NONBLOCK keeps the refusal from waiting for
  // a writer.
  CHECK(std::filesystem::remove(checkpoint_path));
  CHECK(::mkfifo(checkpoint_path.c_str(), 0600) == 0);
  CHECK(VerifyRefusedAt(artifact_source, artifact_root,
                        "source.checkpoint_file", "FIFO artifact"));
  CHECK(std::filesystem::remove(checkpoint_path));
  CHECK(WriteFile(checkpoint_path, checkpoint_content));

  CHECK(VerifyAccepted(artifact_source, artifact_root,
                       "artifacts restored after refusals"));

  const JointMapping two_axis_mapping =
      irmv::policy::BuildJointMapping(two_axis, kRobotTwo);
  CHECK(two_axis_mapping.action == std::vector<std::uint32_t>({1, 0}));
  CHECK(two_axis_mapping.joint_pos == std::vector<std::uint32_t>({0, 1}));
  CHECK(two_axis_mapping.joint_vel == std::vector<std::uint32_t>({1, 0}));

  // -------------------------------------------------------------------------
  // The three-joint document: three joint lists in three different orders, two
  // non-null clip layers and a scaled and a clipped observation term.
  // -------------------------------------------------------------------------
  const DeploymentContract three_orders =
      irmv::policy::ParseDeployment(three_orders_text);
  CHECK(three_orders.action.joints ==
        std::vector<std::string>({"knee", "hip_pitch", "ankle_pitch"}));
  CHECK(three_orders.action.kp == std::vector<double>({100.0, 100.0, 60.0}));
  CHECK(three_orders.action.kd == std::vector<double>({6.0, 6.0, 4.0}));
  CHECK(three_orders.action.wrapper_clip);
  CHECK(three_orders.action.wrapper_clip_ranges.size() == 3);
  CHECK(three_orders.action.wrapper_clip_ranges[0].min == -2.0);
  CHECK(three_orders.action.wrapper_clip_ranges[0].max == 2.0);
  CHECK(!three_orders.action.term_clip);
  CHECK(three_orders.observation.terms[2].scaled);
  CHECK(three_orders.observation.terms[2].scale ==
        std::vector<double>({1.0, 1.0, 1.0}));
  CHECK(three_orders.observation.terms[4].clipped);
  CHECK(three_orders.observation.terms[4].clip[0].min == -30.0);
  CHECK(three_orders.observation.terms[4].clip[0].max == 30.0);
  CHECK(!three_orders.source.training_commit.has_value());
  CHECK(three_orders.source.missing ==
        std::vector<std::string>({"training_commit"}));

  const JointMapping three_orders_mapping =
      irmv::policy::BuildJointMapping(three_orders, kRobotThree);
  CHECK(three_orders_mapping.action == std::vector<std::uint32_t>({1, 2, 0}));
  CHECK(three_orders_mapping.joint_pos ==
        std::vector<std::uint32_t>({0, 1, 2}));
  CHECK(three_orders_mapping.joint_vel ==
        std::vector<std::uint32_t>({2, 0, 1}));

  // A model joint the deployment does not have is refused by name: a partial
  // mapping would leave that joint at a stale target.
  const std::string missing_note = "missing deployment joint";
  CHECK(RefusedToMap(two_axis, kRobotTwoIncomplete, "action.joints[0]",
                     missing_note));
  CHECK(RefusedToMap(three_orders,
                     std::vector<std::string>({"knee", "hip_pitch"}),
                     "action.joints[2]", missing_note));

  // -------------------------------------------------------------------------
  // The normalizer: the disabled form is the only one the fixtures carry, and
  // the three enabled forms are built from the minimal document.
  // -------------------------------------------------------------------------
  {
    json document = json::parse(two_axis_text);
    document["normalizer"] = json::object();
    document["normalizer"]["enabled"] = true;
    document["normalizer"]["embedded"] = true;
    document["normalizer"]["location"] = "model";
    document["normalizer"]["algorithm"] = "mean_std";
    const DeploymentContract contract =
        irmv::policy::ParseDeployment(document.dump());
    CHECK(contract.normalizer.enabled);
    CHECK(contract.normalizer.embedded);
    CHECK(contract.normalizer.location == NormalizerLocation::Model);
    CHECK(contract.normalizer.algorithm == "mean_std");
  }
  {
    json document = json::parse(two_axis_text);
    document["normalizer"] = json::object();
    document["normalizer"]["enabled"] = true;
    document["normalizer"]["embedded"] = false;
    document["normalizer"]["location"] = "application";
    document["normalizer"]["algorithm"] = "mean_std";
    document["normalizer"]["statistics"]["count"] = 4096;
    document["normalizer"]["statistics"]["mean"] = std::vector<double>(15, 0.0);
    document["normalizer"]["statistics"]["std"] = std::vector<double>(15, 1.0);
    const DeploymentContract contract =
        irmv::policy::ParseDeployment(document.dump());
    CHECK(contract.normalizer.location == NormalizerLocation::Application);
    CHECK(contract.normalizer.count == 4096);
    CHECK(contract.normalizer.mean.size() == 15);
    CHECK(contract.normalizer.stddev.size() == 15);

    const std::string note = "non-positive standard deviation";
    json zero_std = document;
    zero_std["normalizer"]["statistics"]["std"][0] = 0.0;
    CHECK(RefusedAt(zero_std.dump(), "normalizer.statistics.std[0]", note));
    zero_std["normalizer"]["statistics"]["std"][0] = -1.0;
    CHECK(RefusedAt(zero_std.dump(), "normalizer.statistics.std[0]", note));

    json wrong_mean = document;
    wrong_mean["normalizer"]["statistics"]["mean"] =
        std::vector<double>(14, 0.0);
    CHECK(RefusedAt(wrong_mean.dump(), "normalizer.statistics.mean",
                    "statistics length"));

    json no_statistics = document;
    no_statistics["normalizer"].erase("statistics");
    CHECK(RefusedAt(no_statistics.dump(), "normalizer.statistics",
                    "enabled normalizer without statistics"));

    json embedded_statistics = document;
    embedded_statistics["normalizer"]["embedded"] = true;
    embedded_statistics["normalizer"]["location"] = "model";
    CHECK(RefusedAt(embedded_statistics.dump(), "normalizer.statistics",
                    "embedded normalizer repeating statistics"));

    json unknown_algorithm = document;
    unknown_algorithm["normalizer"]["algorithm"] = "min_max";
    CHECK(RefusedAt(unknown_algorithm.dump(), "normalizer.algorithm",
                    "unsupported normalizer algorithm"));

    json no_algorithm = document;
    no_algorithm["normalizer"].erase("algorithm");
    CHECK(RefusedAt(no_algorithm.dump(), "normalizer.algorithm",
                    "enabled normalizer without algorithm"));

    json wrong_location = document;
    wrong_location["normalizer"]["location"] = "none";
    CHECK(RefusedAt(wrong_location.dump(), "normalizer.location",
                    "enabled normalizer at location none"));

    json disabled_with_statistics = json::parse(two_axis_text);
    disabled_with_statistics["normalizer"]["statistics"]["count"] = 1;
    CHECK(RefusedAt(disabled_with_statistics.dump(), "normalizer",
                    "disabled normalizer carrying statistics"));
  }

  // -------------------------------------------------------------------------
  // Rejected documents. Every case names the field path of its first
  // violation, so a rejection that moved to another field is a failure too.
  // -------------------------------------------------------------------------
  const json base = json::parse(two_axis_text);
  const auto reject = [&base](const std::string &note, const std::string &path,
                              const std::function<void(json &)> &mutate) {
    json document = base;
    mutate(document);
    return RefusedAt(document.dump(), path, note);
  };

  CHECK(reject("missing root field", "policy_type",
               [](json &d) { d.erase("policy_type"); }));
  CHECK(reject("unknown root field", "extra", [](json &d) { d["extra"] = 1; }));
  CHECK(reject("schema version 2", "schema_version",
               [](json &d) { d["schema_version"] = 2; }));
  CHECK(reject("schema version missing", "schema_version",
               [](json &d) { d.erase("schema_version"); }));
  CHECK(reject("unsupported policy type", "policy_type",
               [](json &d) { d["policy_type"] = "joint_torque"; }));
  CHECK(reject("policy period zero", "policy_period_us",
               [](json &d) { d["policy_period_us"] = 0; }));
  CHECK(reject("policy period not an integer", "policy_period_us",
               [](json &d) { d["policy_period_us"] = 20000.5; }));
  CHECK(reject("unknown model field", "model.extra",
               [](json &d) { d["model"]["extra"] = 1; }));
  CHECK(reject("missing model input", "model.input",
               [](json &d) { d["model"].erase("input"); }));
  CHECK(reject("input dimension mismatch", "model.input.dimension",
               [](json &d) { d["model"]["input"]["dimension"] = 14; }));
  CHECK(reject("output dimension mismatch", "model.output.dimension",
               [](json &d) { d["model"]["output"]["dimension"] = 3; }));
  CHECK(reject("missing action field", "action.kp",
               [](json &d) { d["action"].erase("kp"); }));
  CHECK(reject("gain array too short", "action.kd",
               [](json &d) { d["action"]["kd"] = json::array({1.0}); }));
  CHECK(reject("negative gain", "action.kp[0]",
               [](json &d) { d["action"]["kp"][0] = -1.0; }));
  CHECK(reject("duplicate joint name", "action.joints[1]",
               [](json &d) { d["action"]["joints"][1] = "left"; }));
  CHECK(
      reject("source joint count differs", "action.source_joints", [](json &d) {
        d["action"]["source_joints"] = json::array({"left_joint"});
      }));
  CHECK(reject("joint name too long", "action.joints[0]", [](json &d) {
    d["action"]["joints"][0] = std::string(65, 'a');
  }));
  CHECK(reject("action clip length", "action.clip.term", [](json &d) {
    d["action"]["clip"]["term"] = json::array({ClipRange(-1.0, 1.0)});
  }));
  CHECK(reject("action clip min above max", "action.clip.wrapper[0]",
               [](json &d) {
                 d["action"]["clip"]["wrapper"] =
                     json::array({ClipRange(2.0, -2.0), ClipRange(-2.0, 2.0)});
               }));
  CHECK(reject("unknown clip field", "action.clip.wrapper[0].low", [](json &d) {
    json range = ClipRange(-1.0, 1.0);
    range["low"] = 0.0;
    d["action"]["clip"]["wrapper"] = json::array({range, ClipRange(-1.0, 1.0)});
  }));
  CHECK(reject("reordered action pipeline", "action.order[0]", [](json &d) {
    d["action"]["order"] =
        json::array({"scale", "wrapper_clip", "offset", "term_clip"});
  }));
  CHECK(reject("unknown action stage", "action.order[3]", [](json &d) {
    d["action"]["order"] =
        json::array({"wrapper_clip", "scale", "offset", "clamp"});
  }));
  CHECK(
      reject("unknown last_action stage", "action.last_action.stage",
             [](json &d) { d["action"]["last_action"]["stage"] = "clipped"; }));
  CHECK(reject(
      "last_action initial length", "action.last_action.initial", [](json &d) {
        d["action"]["last_action"]["initial"] = json::array({0.0, 0.0, 0.0});
      }));
  CHECK(reject("observation term count", "observation.terms", [](json &d) {
    d["observation"]["terms"].erase(d["observation"]["terms"].begin());
  }));
  CHECK(reject(
      "observation term order", "observation.terms[0].name", [](json &d) {
        std::swap(d["observation"]["terms"][0], d["observation"]["terms"][1]);
      }));
  CHECK(
      reject("unknown observation term", "observation.terms[0].name",
             [](json &d) { d["observation"]["terms"][0]["name"] = "height"; }));
  CHECK(
      reject("unsupported observation unit", "observation.terms[2].unit",
             [](json &d) { d["observation"]["terms"][2]["unit"] = "deg/s"; }));
  CHECK(
      reject("unsupported observation frame", "observation.terms[1].frame",
             [](json &d) { d["observation"]["terms"][1]["frame"] = "world"; }));
  CHECK(reject("term dimension mismatch", "observation.terms[3].dimension",
               [](json &d) { d["observation"]["terms"][3]["dimension"] = 3; }));
  CHECK(reject(
      "stacked term history", "observation.terms[0].history_length",
      [](json &d) { d["observation"]["terms"][0]["history_length"] = 5; }));
  CHECK(reject("term scale length", "observation.terms[2].scale", [](json &d) {
    d["observation"]["terms"][2]["scale"] = json::array({1.0});
  }));
  CHECK(reject("joint reference length", "observation.joint_pos_rel.reference",
               [](json &d) {
                 d["observation"]["joint_pos_rel"]["reference"] =
                     json::array({0.0});
               }));
  CHECK(reject("joint reference term name", "observation.joint_vel_rel.term",
               [](json &d) {
                 d["observation"]["joint_vel_rel"]["term"] = "joint_pos_rel";
               }));
  CHECK(reject("unknown observation field", "observation.extra",
               [](json &d) { d["observation"]["extra"] = 1; }));
  CHECK(reject("unexplained null provenance", "source.training_commit",
               [](json &d) { d["source"]["training_commit"] = nullptr; }));
  CHECK(reject("missing entry for a present field", "source.missing",
               [](json &d) {
                 d["source"]["missing"] = json::array({"training_repo"});
               }));
  CHECK(reject("unknown missing entry", "source.missing",
               [](json &d) { d["source"]["missing"] = json::array({"foo"}); }));
  CHECK(reject("duplicate missing entry", "source.missing[1]", [](json &d) {
    d["source"]["training_commit"] = nullptr;
    d["source"]["missing"] =
        json::array({"training_commit", "training_commit"});
  }));
  CHECK(reject("malformed digest", "source.checkpoint_sha256", [](json &d) {
    d["source"]["checkpoint_sha256"] = std::string(64, 'Z');
  }));
  CHECK(reject("short digest", "source.checkpoint_sha256",
               [](json &d) { d["source"]["checkpoint_sha256"] = "deadbeef"; }));
  CHECK(reject("unknown source field", "source.extra",
               [](json &d) { d["source"]["extra"] = 1; }));
  CHECK(reject("software version not a string", "source.software.torch",
               [](json &d) { d["source"]["software"]["torch"] = 2.7; }));
  CHECK(reject("missing software block", "source.software",
               [](json &d) { d["source"].erase("software"); }));

  // Non-finite and unreadable documents are refused whole before any field is
  // interpreted: the reference JSON grammar has the NaN/Infinity tokens and
  // numbers that overflow the double range, and neither can reach a contract
  // field.
  const std::string nan_note = "NaN token";
  CHECK(RefusedAt(ReplaceFirst(two_axis_text, "0.5", "NaN"), "", nan_note));
  CHECK(RefusedAt(ReplaceFirst(two_axis_text, "100.0", "Infinity"), "",
                  "Infinity token"));
  CHECK(RefusedAt(ReplaceFirst(two_axis_text, "0.1", "-Infinity"), "",
                  "negative Infinity token"));
  CHECK(RefusedAt(ReplaceFirst(two_axis_text, "100.0", "1e400"), "",
                  "overflowing number"));
  CHECK(RefusedAt("{ not json", "", "truncated document"));
  CHECK(RefusedAt("", "", "empty document"));
  CHECK(RefusedAt("[]", "", "document that is not an object"));

  std::cout << "deployment_test: ok\n";
  return 0;
}
