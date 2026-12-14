#include "elbow_gravity.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <pugixml.hpp>
#include <sstream>

#include "irmv/configuration/sha256.hpp"
#include "parse_helpers.hpp"

namespace irmv::configuration {
namespace {

using detail::Fail;
using protocol::FeedbackSnapshot;
using Node = pugi::xml_node;
constexpr auto kPath = "application.initialization.elbow_gravity_compensation";
constexpr auto kUrdf = "robot_model.urdf_path";

struct Vec {
  double x{}, y{}, z{};
};

Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec operator*(double s, Vec a) { return {s * a.x, s * a.y, s * a.z}; }
double Dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec Cross(Vec a, Vec b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vec Rotate(Vec v, Vec axis, double angle) {
  const double c = std::cos(angle);
  return c * v + std::sin(angle) * Cross(axis, v) +
         ((1 - c) * Dot(axis, v)) * axis;
}

struct Joint {
  Vec offset, rpy, axis;
  std::size_t index = protocol::kMaxJoints;  // Fixed joint.

  Vec ToParent(Vec v, const FeedbackSnapshot &fb) const {
    if (index != protocol::kMaxJoints) v = Rotate(v, axis, fb.joints[index].q);
    v = Rotate(v, {1, 0, 0}, rpy.x);
    v = Rotate(v, {0, 1, 0}, rpy.y);
    return Rotate(v, {0, 0, 1}, rpy.z);
  }
};

struct Load {
  Joint joint;
  Vec local_moment;
  double mass{};
  double moment_bound{};
  std::vector<Load> children;

  // Sum mass * COM about this joint, expressed in the child link frame.
  Vec Moment(const FeedbackSnapshot &fb) const {
    Vec result = local_moment;
    for (const auto &child : children) {
      result = result + child.mass * child.joint.offset +
               child.joint.ToParent(child.Moment(fb), fb);
    }
    return result;
  }
};

struct Arm {
  Load elbow;
  std::vector<Joint> ancestors;  // Elbow parent up to the upright root.
  double scale{}, cap{};
};

std::string Required(Node node, const char *key) {
  std::string value = node.attribute(key).value();
  if (value.empty()) Fail(kUrdf, std::string("missing ") + key);
  return value;
}

template <typename... Values>
void Numbers(const std::string &text, Values &...values) {
  std::istringstream input(text);
  input.imbue(std::locale::classic());
  if (!(input >> ... >> values) || !(input >> std::ws).eof() ||
      !(std::isfinite(values) && ...)) {
    Fail(kUrdf, "invalid numeric attribute: " + text);
  }
}

Vec Vector(Node node, const char *key) {
  Vec result;
  if (node.attribute(key)) {
    Numbers(Required(node, key), result.x, result.y, result.z);
  }
  return result;
}

struct Tree {
  const RuntimeConfig &runtime;
  std::map<std::string, Node> links, joints, incoming;
  std::multimap<std::string, Node> outgoing;

  Tree(const RuntimeConfig &config, Node robot) : runtime(config) {
    for (Node link : robot.children("link")) {
      if (!links.emplace(Required(link, "name"), link).second)
        Fail(kUrdf, "duplicate link");
    }
    for (Node j : robot.children("joint")) {
      const auto parent = Required(j.child("parent"), "link");
      const auto child = Required(j.child("child"), "link");
      if (!links.count(parent) || !links.count(child) ||
          !joints.emplace(Required(j, "name"), j).second ||
          !incoming.emplace(child, j).second)
        Fail(kUrdf, "unknown link, duplicate joint or multiple parents");
      outgoing.emplace(parent, j);
    }
    if (links.size() != incoming.size() + 1)
      Fail(kUrdf, "expected one root link");
    for (const auto &entry : links) {
      auto name = entry.first;
      std::size_t depth = 0;
      while (incoming.count(name)) {
        if (++depth > protocol::kMaxJoints)
          Fail(kUrdf, "cyclic or excessively deep joint tree");
        name = Required(incoming.at(name).child("parent"), "link");
      }
    }
  }

  Joint ReadJoint(Node j) const {
    Joint result;
    result.offset = Vector(j.child("origin"), "xyz");
    result.rpy = Vector(j.child("origin"), "rpy");
    const auto type = Required(j, "type");
    if (type == "fixed") return result;
    const auto name = Required(j, "name");
    const auto &names = runtime.joint_names;
    const auto it = std::find(names.begin(), names.end(), name);
    if ((type != "revolute" && type != "continuous") || j.child("mimic") ||
        it == names.end())
      Fail(kUrdf, "unsupported or unobserved arm joint " + name);
    result.index = it - names.begin();
    const Vec axis =
        j.child("axis") ? Vector(j.child("axis"), "xyz") : Vec{1, 0, 0};
    const double length = std::hypot(axis.x, axis.y, axis.z);
    if (!(length > 1e-12) || !std::isfinite(length))
      Fail(kUrdf, "invalid axis for " + name);
    result.axis = (1 / length) * axis;
    return result;
  }

  Load ReadLoad(Node j) const {
    Load load;
    load.joint = ReadJoint(j);
    const auto name = Required(j.child("child"), "link");
    const auto inertial = links.at(name).child("inertial");
    if (!inertial) Fail(kUrdf, "missing inertial data for " + name);
    Numbers(Required(inertial.child("mass"), "value"), load.mass);
    if (load.mass < 0) Fail(kUrdf, "negative mass for " + name);
    const Vec com = Vector(inertial.child("origin"), "xyz");
    load.local_moment = load.mass * com;
    load.moment_bound = load.mass * std::hypot(com.x, com.y, com.z);
    const auto range = outgoing.equal_range(name);
    for (auto it = range.first; it != range.second; ++it) {
      load.children.push_back(ReadLoad(it->second));
      const auto &child = load.children.back();
      const Vec offset = child.joint.offset;
      load.mass += child.mass;
      load.moment_bound +=
          child.moment_bound +
          child.mass * std::hypot(offset.x, offset.y, offset.z);
    }
    if (!std::isfinite(load.mass) ||
        !(load.moment_bound < std::numeric_limits<double>::max() / 100))
      Fail(kUrdf, "unrepresentable mass or moment for " + name);
    return load;
  }
};

}  // namespace

struct ElbowGravity {
  std::vector<Arm> arms;
};

std::shared_ptr<const ElbowGravity> detail::LoadElbowGravity(
    const Json &settings, const RuntimeConfig &runtime, Json &identity) {
  if (!settings.is_object() || settings.empty())
    Fail(kPath, "expected one or both elbow joint names");
  if (runtime.urdf_path.empty())
    Fail(kUrdf, "required for elbow gravity compensation");
  std::ifstream input(runtime.urdf_path, std::ios::binary);
  if (!input) Fail(kUrdf, "cannot read URDF " + runtime.urdf_path.string());
  const std::string bytes(std::istreambuf_iterator<char>(input), {});
  pugi::xml_document doc;
  if (!doc.load_buffer(bytes.data(), bytes.size()) || !doc.child("robot") ||
      doc.child("robot").next_sibling())
    Fail(kUrdf, "expected a URDF robot in " + runtime.urdf_path.string());
  Tree tree(runtime, doc.child("robot"));
  auto model = std::make_shared<ElbowGravity>();
  identity["urdf_sha256"] = Sha256(bytes);
  for (const auto &item : settings.items()) {
    const auto &name = item.key();
    const auto path = std::string(kPath) + "." + name;
    if ((name != "left_elbow_joint" && name != "right_elbow_joint") ||
        !tree.joints.count(name))
      Fail(path, "expected an elbow joint present in the URDF");
    const auto &options = ObjectMember(settings, name, kPath);
    auto &arm = model->arms.emplace_back();
    arm.scale = FiniteMember(options, "scale", path);
    arm.cap = FiniteMember(options, "max_torque_nm", path);
    if (options.size() != 2 || arm.scale <= 0 || arm.scale > 1)
      Fail(path, "expected scale in (0, 1] and max_torque_nm");
    Node joint = tree.joints.at(name);
    arm.elbow = tree.ReadLoad(joint);
    const auto index = arm.elbow.joint.index;
    if (index == protocol::kMaxJoints || !(arm.elbow.mass > 0))
      Fail(path, "requires a movable elbow and positive subtree mass");
    if (arm.cap <= 0 || arm.cap > runtime.max_tau_ff[index] ||
        arm.cap > runtime.torque_limits[index])
      Fail(path + ".max_torque_nm",
           "must be positive and within runtime limits");
    auto parent = Required(joint.child("parent"), "link");
    while (tree.incoming.count(parent)) {
      joint = tree.incoming.at(parent);
      arm.ancestors.push_back(tree.ReadJoint(joint));
      parent = Required(joint.child("parent"), "link");
    }
    identity[name] = {{"scale", arm.scale}, {"max_torque_nm", arm.cap}};
  }
  return model;
}

void ApplyElbowGravity(const ElbowGravity &model,
                       const protocol::FeedbackSnapshot &feedback, double blend,
                       protocol::JointVector &targets) {
  for (const auto &arm : model.arms) {
    const auto &elbow = arm.elbow.joint;
    // dU/dq = g * z_root dot (axis cross sum(m_i * r_i)).
    Vec derivative = Cross(elbow.axis, arm.elbow.Moment(feedback));
    derivative = elbow.ToParent(derivative, feedback);
    for (const auto &joint : arm.ancestors)
      derivative = joint.ToParent(derivative, feedback);
    const double torque = arm.scale * 9.81 * derivative.z;
    targets.tau_ff[elbow.index] = blend * std::clamp(torque, -arm.cap, arm.cap);
  }
}

}  // namespace irmv::configuration
