#!/usr/bin/env python3
"""Explicit URDF -> free-base MuJoCo asset preparation; never edits source assets.

Run in the pinned simulation Python, with --metadata-python pointing at an ONNX
metadata reader environment. Output must be a new ignored build directory; it
receives the built asset plus the four generated run layers: run.json,
instance.json, model.json and simulation.json.
--run is the run-layer template (runtime, application, input, telemetry, dds);
--simulation is the preparation input (schema_version, engine, physics_dt_us and
the physical profile in physics). Preparation never guesses missing physical
limits: they come from positive URDF limit velocity/effort or an explicit
--model reference.
--initial-pose optionally overrides the spawn stance. By default both legs
start at zero and other joints use the policy default_q.
"""

import argparse
import hashlib
import json
import math
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from simulation.assets import (
    closure,
    collision_support_z,
    engine_identity,
    sha256,
    stl_obj,
)

PREPARED_BINDING_FIELDS = {
    "model_path",
    "asset_sha256",
    "base_body",
    "imu_site",
    "weld_name",
    "joint_mapping",
}
PHYSICS_FIELDS = (
    "leg_armature",
    "foot_armature",
    "joint_damping",
    "joint_frictionloss",
    "contact_friction",
    "ground_clearance_m",
    "self_collision",
)


def initial_stance(names, movable, default_q, initial_pose):
    """Return the prepared stance in policy-joint order.

    Both legs start at zero unless an explicit stance supplies every angle.
    All spawn angles must be finite and within URDF limits.
    """
    if initial_pose is None:
        leg_joints = {
            "hip_pitch",
            "hip_roll",
            "hip_yaw",
            "knee",
            "ankle_pitch",
            "ankle_roll",
        }
        initial_pose = {
            name: (
                0.0
                if name.startswith(("left_", "right_"))
                and name.split("_", 1)[1].removesuffix("_joint") in leg_joints
                else value
            )
            for name, value in zip(names, default_q)
        }
    if not isinstance(initial_pose, dict):
        raise ValueError("initial pose must be a joint-name to angle object")
    missing = set(names) - set(initial_pose)
    extra = set(initial_pose) - set(names)
    if missing or extra:
        raise ValueError(
            f"initial pose joints differ from controlled joints: missing={sorted(missing)}, extra={sorted(extra)}"
        )
    stance = []
    for name in names:
        value = initial_pose[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"initial pose {name} must be a finite number")
        value = float(value)
        limit = movable[name].find("limit")
        if limit is None:
            raise ValueError(f"URDF joint {name} has no limit")
        try:
            lower, upper = float(limit.get("lower")), float(limit.get("upper"))
        except (TypeError, ValueError):
            raise ValueError(f"URDF joint {name} has invalid limits") from None
        if not math.isfinite(value) or not lower <= value <= upper:
            raise ValueError(
                f"initial pose {name}={value} is outside URDF limits [{lower}, {upper}]"
            )
        stance.append(value)
    return stance


def load_initial_pose(value):
    """Accept an inline JSON object or a path to a JSON file."""
    if value is None:
        return None
    if value.lstrip().startswith("{"):
        return json.loads(value)
    return json.loads(Path(value).read_text())


def _profile_policy_paths(run, run_path):
    """Exact policy byte sources declared by provisioned control profiles.

    A dormant profile stays optional at preparation time, but every alternate
    policy file that is present is bound into the prepared manifest so a later
    profile selection cannot silently substitute different policy bytes.
    """
    run_path = Path(run_path).resolve()
    paths = []
    profiles = run.get("parallel_control_profiles")
    if not isinstance(profiles, list):
        return paths
    for profile in profiles:
        if not isinstance(profile, dict):
            continue
        overrides = profile.get("overrides")
        if not isinstance(overrides, dict):
            continue
        application = overrides.get("application")
        if not isinstance(application, dict):
            continue
        policy = application.get("policy")
        if not isinstance(policy, dict):
            continue
        value = policy.get("model_path")
        if not isinstance(value, str) or not value:
            continue
        path = Path(value)
        if not path.is_absolute():
            path = run_path.parent / path
        path = path.resolve()
        if path.is_file():
            paths.append(path)
    return paths


def _named(mapping, names, label):
    """Require an explicit joint-name map; never broadcast an unrelated entry."""
    if not isinstance(mapping, dict):
        raise ValueError(f"{label} must be an object")
    if set(mapping) != set(names):
        missing = sorted(set(names) - set(mapping))
        extra = sorted(set(mapping) - set(names))
        raise ValueError(
            f"{label} must name exactly the controlled joints: missing={missing}, extra={extra}"
        )
    return {name: mapping[name] for name in names}


def _positive(value):
    if isinstance(value, bool):
        return None
    if isinstance(value, str):
        try:
            value = float(value)
        except ValueError:
            return None
    elif isinstance(value, (int, float)):
        value = float(value)
    else:
        return None
    return value if math.isfinite(value) and value > 0 else None


def _reference_limits(path, names):
    """Velocity/torque limits of an existing model document, by joint name."""
    if path is None:
        return {}
    document = json.loads(Path(path).read_text())
    if document.get("schema_version") != 1:
        raise ValueError("--model must declare schema_version 1")
    joints = document.get("joints")
    if not isinstance(joints, list):
        raise ValueError("--model must declare a joints list")
    limits = {}
    for joint in joints:
        name = joint.get("name") if isinstance(joint, dict) else None
        if name in names:
            limits[name] = joint
    return limits


def _model_limits(names, movable, reference):
    """Physical requirements from the URDF, falling back to --model only."""
    limits = []
    for name in names:
        limit = movable[name].find("limit")
        if limit is None:
            raise ValueError(f"URDF joint {name} has no limit")
        velocity = _positive(limit.get("velocity"))
        torque = _positive(limit.get("effort"))
        if velocity is None or torque is None:
            fallback = reference.get(name)
            if fallback is None:
                raise ValueError(
                    f"URDF joint {name} has no positive limit velocity/effort; "
                    "pass --model with that joint's velocity_limit and torque_limit"
                )
            if velocity is None:
                velocity = _positive(fallback.get("velocity_limit"))
            if torque is None:
                torque = _positive(fallback.get("torque_limit"))
            if velocity is None or torque is None:
                raise ValueError(
                    f"--model joint {name} lacks a positive velocity_limit/torque_limit"
                )
        limits.append((velocity, torque))
    return limits


def _policy_contract(urdf, policy, metadata_python):
    """Read the frozen deployment contract from the policy's ONNX metadata."""
    contract = json.loads(
        subprocess.check_output(
            [
                metadata_python,
                "-c",
                'import onnx,sys; m=onnx.load(sys.argv[1]); print(next(p.value for p in m.metadata_props if p.key=="irmv.deployment"))',
                str(policy),
            ],
            text=True,
            timeout=30,
        )
    )
    if contract["source"]["asset_revision"] != sha256(urdf):
        raise ValueError("policy source URDF digest mismatch")
    return contract


def _preparation_source(simulation):
    """Validate the preparation-only simulation input and its physics profile."""
    source = json.loads(Path(simulation).read_text())
    if source.get("schema_version") != 1:
        raise ValueError("simulation preparation input requires schema_version 1")
    prepared_fields = PREPARED_BINDING_FIELDS & set(source)
    if prepared_fields:
        raise ValueError(
            "simulation preparation input must not contain prepared asset bindings: "
            + ", ".join(sorted(prepared_fields))
        )
    engine = source.get("engine")
    if engine != "mujoco_warp":
        raise ValueError("simulation preparation input must select engine mujoco_warp")
    if "physics" not in source:
        raise ValueError("simulation preparation input must contain a physics object")
    physics = source["physics"]
    if not isinstance(physics, dict):
        raise ValueError("simulation physics must be an object")
    if "physics_dt_us" in physics:
        raise ValueError("physics_dt_us belongs at the simulation top level")
    physics_dt = source.get("physics_dt_us")
    if (
        isinstance(physics_dt, bool)
        or not isinstance(physics_dt, int)
        or physics_dt <= 0
    ):
        raise ValueError(
            "simulation preparation input requires a positive integer physics_dt_us"
        )
    missing = [key for key in PHYSICS_FIELDS if key not in physics]
    if missing:
        raise ValueError("simulation physics is missing fields: " + ", ".join(missing))
    physical = dict(physics, physics_dt_us=physics_dt)
    if physical["self_collision"] is not False:
        raise ValueError(
            "this profile converter only supports explicit disabled self collision"
        )
    return source, engine, physics, physics_dt, physical


def _root_link(root):
    """The URDF link no joint claims as a child, which becomes the free base."""
    children = {
        child.get("link")
        for joint in root.findall("joint")
        for child in joint.findall("child")
        if child.get("link")
    }
    roots = [
        link.get("name")
        for link in root.findall("link")
        if link.get("name") and link.get("name") not in children
    ]
    if len(roots) != 1:
        raise ValueError(
            "URDF must declare exactly one root link, found: "
            + ", ".join(sorted(roots))
        )
    return roots[0]


def _mesh_source(urdf, filename):
    """Resolve one URDF mesh reference to a source file and manifest key.

    A ROS package keeps the URDF in `urdf/` beside `meshes/`, so
    `package://<package>/<path>` resolves against the package root, the URDF
    directory's parent. Bare relative paths resolve against the URDF's own
    directory. Both are confined to the root that was chosen.
    """
    if filename.startswith("package://"):
        relative = filename[len("package://") :]
        if "/" not in relative:
            raise ValueError(f"package mesh has no package-relative path: {filename}")
        _package, rest = relative.split("/", 1)
        root = urdf.parent.parent
        source = (root / rest).resolve()
    elif filename.startswith("file://"):
        root = urdf.parent
        source = Path(filename[len("file://") :]).resolve()
    else:
        root = urdf.parent
        source = (root / filename).resolve()
    try:
        key = source.relative_to(root).as_posix()
    except ValueError as error:
        raise ValueError(f"mesh leaves its bundle: {filename}") from error
    if not source.is_file():
        raise ValueError(f"mesh does not exist: {source}")
    return source, key


def _body(root, name):
    """Find a compiled MuJoCo body by URDF link name, never by position."""
    if not isinstance(name, str) or not name:
        raise ValueError("URDF link name must be a non-empty string")
    for body in root.iter("body"):
        if body.get("name") == name:
            return body
    return None


def _shared_model_document(reference_model):
    if reference_model is None:
        return None
    document = json.loads(Path(reference_model).read_text())
    return document if document.get("parallel_bindings") else None


def _engine_joint_order(reference_model, policy_names):
    """Native engine order: model logical order for a shared model.

    A reversed policy action order is legal. Legacy and non-shared preparation
    keeps the policy order exactly as before.
    """
    document = _shared_model_document(reference_model)
    if document is None:
        return list(policy_names)
    model_names = [joint["name"] for joint in document["joints"]]
    if set(model_names) != set(policy_names):
        raise ValueError(
            "shared model logical joints must exactly match the prepared policy"
        )
    return model_names


def _values_in_engine_order(policy_names, values, engine_names, label):
    if len(values) != len(policy_names):
        raise ValueError(f"{label} must match the action joint count")
    by_name = dict(zip(policy_names, values))
    if set(by_name) != set(engine_names):
        raise ValueError(f"{label} must name exactly the prepared engine joints")
    return [by_name[name] for name in engine_names]


def _defaults_in_engine_order(policy_names, default_q, engine_names):
    return _values_in_engine_order(
        policy_names, default_q, engine_names, "policy default_q"
    )


def _shared_engine_mapping(reference_model, engine_names):
    """Attest the converter's ordered engine axes for a shared binding model.

    Legacy or ordinary assets carry no mapping field. A shared model's prepared
    manifest binds the exact ordered joint/actuator names the converter emitted
    so a reordered configuration cannot reuse the same closure and stance.
    """
    if _shared_model_document(reference_model) is None:
        return None
    return [dict(joint=name, actuator=name) for name in engine_names]


def _prepare_asset(
    urdf,
    policy,
    output,
    source,
    contract,
    initial_pose,
    reference_model,
    imu_link,
    policy_sources=(),
):
    """Convert one URDF into a private MJCF bundle and write its manifest.

    The free base is the URDF root link, never a fixed name. The IMU site is
    mounted at the origin and identity orientation of the model-declared link,
    so its body axes are exactly that link's axes.
    """
    import mujoco as mj

    policy_names = contract["action"]["joints"]
    engine_names = _engine_joint_order(reference_model, policy_names)
    default_q = _defaults_in_engine_order(
        policy_names, contract["action"]["default_q"], engine_names
    )
    tree = ET.parse(urdf)
    root = tree.getroot()
    movable = {
        j.get("name"): j for j in root.findall("joint") if j.get("type") != "fixed"
    }
    if set(movable) != set(policy_names) or any(
        j.get("type") != "revolute" for j in movable.values()
    ):
        raise ValueError("URDF movable joints must exactly match policy")
    links = {link.get("name") for link in root.findall("link")}
    if imu_link is not None and imu_link not in links:
        raise ValueError("IMU link is not in the URDF: " + str(imu_link))
    model_id = root.get("name") or urdf.stem
    urdf_limits = {}
    for name in policy_names:
        limit = movable[name].find("limit")
        if limit is None:
            raise ValueError(f"URDF joint {name} has no limit")
        try:
            urdf_limits[name] = (
                float(limit.get("lower")),
                float(limit.get("upper")),
            )
        except (TypeError, ValueError):
            raise ValueError(f"URDF joint {name} has invalid limits") from None
    q = initial_stance(engine_names, movable, default_q, initial_pose)
    # Fail closed before creating any output: a bare URDF needs an explicit
    # model reference for its physical velocity/torque requirements.
    reference = _reference_limits(reference_model, policy_names)
    physical_limits = _values_in_engine_order(
        policy_names,
        _model_limits(policy_names, movable, reference),
        engine_names,
        "physical limits",
    )
    base_body = _root_link(root)
    output.mkdir(parents=True, exist_ok=False)
    (output / "meshes").mkdir()
    sources = {urdf.name: sha256(urdf)}
    for node in root.iter("mesh"):
        source_path, key = _mesh_source(urdf, node.get("filename"))
        sources[key] = sha256(source_path)
        dest = output / "meshes" / Path(source_path.name).with_suffix(".obj")
        if dest.exists() and dest.read_text() != stl_obj(source_path.read_bytes()):
            raise ValueError("mesh basename collision")
        dest.write_text(stl_obj(source_path.read_bytes()))
        node.set("filename", str(dest))
    ext = ET.SubElement(root, "mujoco")
    ET.SubElement(
        ext,
        "compiler",
        fusestatic="false",
        discardvisual="false",
        balanceinertia="false",
    )
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        intermediate = Path(tmp) / "source.urdf"
        tree.write(intermediate)
        model = mj.MjModel.from_xml_path(str(intermediate))
        intermediate_xml = Path(tmp) / "converted.xml"
        mj.mj_saveLastXML(str(intermediate_xml), model)
        xml = ET.parse(intermediate_xml)
    # Reuse the same links and converted meshes for Studio, confined to the
    # prepared directory. The source URDF remains the policy-bound input.
    root.remove(ext)
    for node in root.iter("mesh"):
        node.set("filename", "meshes/" + Path(node.get("filename")).name)
    tree.write(output / "robot.urdf", encoding="utf-8")
    r = xml.getroot()
    compiler = r.find("compiler")
    compiler.set("meshdir", "meshes")
    compiler.set("autolimits", "true")
    for node in r.findall("./asset/mesh"):
        node.set("file", Path(node.get("file")).name)
    opt = r.find("option")
    if opt is None:
        opt = ET.SubElement(r, "option")
    opt.set("timestep", str(source["physics_dt_us"] / 1e6))
    opt.set("gravity", "0 0 -9.81")
    opt.set("iterations", "100")
    opt.set("tolerance", "1e-10")
    base = _body(r, base_body)
    if base is None:
        raise ValueError("root link is not a compiled MuJoCo body: " + base_body)
    ET.SubElement(base, "freejoint", name="root")
    imu_body = base_body
    site_body = base
    if imu_link is not None:
        site_body = _body(r, imu_link)
        if site_body is None:
            raise ValueError("IMU link is not a compiled MuJoCo body: " + str(imu_link))
        imu_body = imu_link
    ET.SubElement(site_body, "site", name="imu", pos="0 0 0", quat="1 0 0 0")
    for joint in r.findall(".//joint"):
        name = joint.get("name")
        if name in engine_names:
            joint.set(
                "armature",
                str(
                    source["physics"]["foot_armature"]
                    if "ankle" in name
                    else source["physics"]["leg_armature"]
                ),
            )
            joint.set("damping", str(source["physics"]["joint_damping"]))
            joint.set("frictionloss", str(source["physics"]["joint_frictionloss"]))
            joint.attrib.pop("actuatorfrcrange", None)
    for geom in r.findall(".//geom"):
        geom.set("friction", " ".join(map(str, source["physics"]["contact_friction"])))
        if geom.get("contype", "1") != "0":
            geom.set("contype", "1")
            geom.set("conaffinity", "2")
    ET.SubElement(
        r.find("worldbody"),
        "geom",
        name="ground",
        type="plane",
        size="5 5 .1",
        contype="2",
        conaffinity="1",
        friction=" ".join(map(str, source["physics"]["contact_friction"])),
    )
    equality = ET.SubElement(r, "equality")
    ET.SubElement(
        equality,
        "weld",
        name="support",
        body1=base_body,
        solref=".002 1",
        solimp=".9999 .9999 .001",
    )
    motors = ET.SubElement(r, "actuator")
    for name in engine_names:
        ET.SubElement(
            motors,
            "motor",
            name=name,
            joint=name,
            gear="1",
            ctrllimited="false",
            forcelimited="false",
        )
    sensors = ET.SubElement(r, "sensor")
    ET.SubElement(
        sensors, "framequat", name="orientation", objtype="site", objname="imu"
    )
    ET.SubElement(sensors, "gyro", name="angular_velocity", site="imu")
    ET.SubElement(sensors, "accelerometer", name="specific_force", site="imu")
    path = output / "robot.xml"
    xml.write(path)
    model = mj.MjModel.from_xml_path(str(path))
    data = mj.MjData(model)
    for name, value in zip(engine_names, q):
        data.qpos[
            model.jnt_qposadr[mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name)]
        ] = value
    mj.mj_forward(model, data)  # CPU kinematics only, no CPU stepping.
    # Support is the lowest compiled collision point, not a visual bounding
    # sphere. URDF collision boxes/cylinders/spheres have no mesh data id, so
    # their support must come from the primitive's own size and orientation.
    kinds = {
        mj.mjtGeom.mjGEOM_BOX: "box",
        mj.mjtGeom.mjGEOM_CYLINDER: "cylinder",
        mj.mjtGeom.mjGEOM_SPHERE: "sphere",
        mj.mjtGeom.mjGEOM_MESH: "mesh",
    }
    lowest = None
    for i in range(model.ngeom):
        if model.geom_contype[i] != 1:
            continue
        kind = kinds.get(int(model.geom_type[i]))
        if kind is None:
            raise ValueError("unsupported collision geometry type")
        vertices = ()
        if kind == "mesh":
            mesh = int(model.geom_dataid[i])
            if mesh < 0:
                raise ValueError("mesh collision geom has no mesh data")
            start = model.mesh_vertadr[mesh]
            count = model.mesh_vertnum[mesh]
            vertices = model.mesh_vert[start : start + count]
        zmin = collision_support_z(
            kind,
            [float(x) for x in model.geom_size[i]],
            data.geom_xmat[i].reshape(3, 3).tolist(),
            [float(x) for x in data.geom_xpos[i]],
            vertices,
        )
        lowest = zmin if lowest is None else min(lowest, zmin)
    if lowest is None:
        raise ValueError("no collision geometry for initial support")
    height = -lowest + source["physics"]["ground_clearance_m"]
    initial_geometry = dict(
        initial_base_position=[0, 0, height],
        initial_base_quaternion=[1, 0, 0, 0],
        initial_joint_position=q,
    )
    primary_policy_digest = sha256(policy)
    engine_mapping = _shared_engine_mapping(reference_model, engine_names)
    admitted_policy_digests = {
        sha256(path) for path in policy_sources if Path(path).is_file()
    }
    admitted_policy_digests.discard(primary_policy_digest)
    alternate_policy_digests = sorted(admitted_policy_digests)
    manifest = dict(
        source_urdf_sha256=sha256(urdf),
        source_dependencies=dict(sorted(sources.items())),
        source_closure_digest=hashlib.sha256(
            json.dumps(sources, sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest(),
        historical_training_mesh_bytes_attested=False,
        policy_sha256=primary_policy_digest,
        physical_profile=dict(source["physics"], physics_dt_us=source["physics_dt_us"]),
        simulation_source=source,
        conversion="MuJoCo URDF inertias/fixed links preserved; free root link/weld/direct motors/body IMU/flat plane added; STL converted to OBJ preserving binary32 triangle coordinates (no decimation); convex mesh collision; self collision disabled; no implicit PD/clipping",
        tau_est="qfrc_actuator at mapped joint DOF; excludes constraint reactions",
        imu="site wxyz world orientation; gyro body rad/s; acceleration body specific force including upward gravity at rest",
        collision_support_version=1,
        initial_height_m=height,
        initial_geometry=initial_geometry,
        prepared_closure=closure(path),
        base_body=base_body,
        imu_link=imu_link,
        imu_body=imu_body,
    )
    if alternate_policy_digests:
        manifest["policy_sha256_alternates"] = alternate_policy_digests
    if engine_mapping is not None:
        manifest["engine_mapping"] = engine_mapping
    path.with_suffix(".manifest.json").write_text(json.dumps(manifest, indent=2))
    return dict(
        path=path,
        model_id=model_id,
        names=engine_names,
        q=q,
        urdf_limits=urdf_limits,
        physical_limits=physical_limits,
        base_body=base_body,
        imu_site="imu",
        imu_body=imu_body,
        weld_name="support",
        initial_base_position=initial_geometry["initial_base_position"],
        initial_base_quaternion=initial_geometry["initial_base_quaternion"],
        initial_joint_position=dict(zip(engine_names, q)),
        joint_mapping={name: dict(joint=name, actuator=name) for name in engine_names},
        asset_sha256=manifest["prepared_closure"]["digest"],
        engine_sha256=engine_identity()[0],
        manifest=manifest,
        source=source,
    )


def prepare_asset(
    urdf,
    policy,
    output,
    simulation,
    metadata_python,
    initial_pose=None,
    reference_model=None,
    imu_link=None,
    policy_sources=None,
):
    """Build only the prepared XML closure for a Sim launch.

    Unlike `prepare`, this writes no run, instance or model layer: a launch
    preserves the operator's configured deployment and canonical model.
    """
    urdf, policy, output = (
        Path(urdf).resolve(),
        Path(policy).resolve(),
        Path(output).resolve(),
    )
    contract = _policy_contract(urdf, policy, metadata_python)
    source, _, _, _, _ = _preparation_source(simulation)
    return _prepare_asset(
        urdf,
        policy,
        output,
        source,
        contract,
        initial_pose,
        reference_model,
        imu_link,
        policy_sources or (),
    )


def prepare(
    urdf,
    policy,
    output,
    run,
    simulation,
    metadata_python,
    initial_pose=None,
    model_id=None,
    revision="1",
    model=None,
):
    reference_path = model
    urdf, policy, output = (
        Path(urdf).resolve(),
        Path(policy).resolve(),
        Path(output).resolve(),
    )
    contract = _policy_contract(urdf, policy, metadata_python)
    source, engine, physics, physics_dt, _ = _preparation_source(simulation)
    cfg = json.loads(Path(run).read_text())
    if cfg.get("schema_version") != 1:
        raise ValueError("run template requires schema_version 1")
    if "robot" in cfg:
        raise ValueError(
            "run template uses the retired single-file robot object; "
            "migrate it to the run/instance/model layers"
        )
    retired = [key for key in ("deployment", "backend", "simulation") if key in cfg]
    if retired:
        raise ValueError(
            "run template must not declare "
            + ", ".join(sorted(retired))
            + "; pass the simulation input with --simulation"
        )
    if cfg.get("ankle_control_space") or cfg.get("parallel_control_space"):
        raise ValueError(
            "parallel bindings require asset-only preparation; share the "
            "existing model/geometry instead of regenerating a stripped model"
        )
    if cfg.get("parallel_control_profiles"):
        raise ValueError(
            "parallel control profiles require asset-only preparation; share "
            "the existing model/geometry instead of regenerating a stripped model"
        )
    policy_names = contract["action"]["joints"]
    names = policy_names
    if "joint_position_limits" in cfg:
        if not isinstance(cfg["joint_position_limits"], dict):
            raise ValueError("joint_position_limits must be an object")
        unknown = set(cfg["joint_position_limits"]) - set(names)
        if unknown:
            raise ValueError(
                "joint_position_limits names unknown controlled joints: "
                + ", ".join(sorted(unknown))
            )
    bundle = _prepare_asset(
        urdf,
        policy,
        output,
        source,
        contract,
        initial_pose,
        reference_path,
        None,
        _profile_policy_paths(cfg, Path(run)),
    )
    model_id = model_id or bundle["model_id"]
    names = bundle["names"]
    urdf_limits = bundle["urdf_limits"]
    physical_limits = bundle["physical_limits"]
    default_q = _values_in_engine_order(
        policy_names, contract["action"]["default_q"], names, "policy default_q"
    )
    kp = _values_in_engine_order(
        policy_names, contract["action"]["kp"], names, "policy kp"
    )
    kd = _values_in_engine_order(
        policy_names, contract["action"]["kd"], names, "policy kd"
    )
    path = bundle["path"]

    cfg["runtime"]["damping"]["kd"] = _named(
        cfg["runtime"]["damping"]["kd"], names, "runtime.damping.kd"
    )
    for field in ("joint_velocity_limits", "torque_limits", "target_velocity_limits"):
        cfg["runtime"]["safety"][field] = _named(
            cfg["runtime"]["safety"][field],
            names,
            "runtime.safety." + field,
        )
    for field in ("kp", "kd", "tau_ff"):
        cfg["runtime"]["safety"]["command_limits"][field] = _named(
            cfg["runtime"]["safety"]["command_limits"][field],
            names,
            "runtime.safety.command_limits." + field,
        )
    for field in cfg["runtime"]["continuity"]:
        cfg["runtime"]["continuity"][field] = _named(
            cfg["runtime"]["continuity"][field],
            names,
            "runtime.continuity." + field,
        )
    if "joint_position_limits" in cfg:
        limits = cfg["joint_position_limits"]
        # Optional narrowing is preserved by exact name; it is never broadcast
        # from an unrelated illustrative entry.
        cfg["joint_position_limits"] = {
            name: dict(limits[name]) for name in names if name in limits
        }
    init = cfg["application"]["initialization"]
    if "target_position" not in init:
        init["target_position"] = dict(zip(names, default_q))
    else:
        init["target_position"] = _named(
            init["target_position"], names, "application.initialization.target_position"
        )
    if "gains" in init:
        init["gains"] = _named(init["gains"], names, "application.initialization.gains")
        for name, gain in init["gains"].items():
            if not isinstance(gain, dict) or set(gain) != {"kp", "kd"}:
                raise ValueError(
                    f"application.initialization.gains.{name} must declare kp and kd"
                )
    else:
        init["gains"] = {
            n: dict(kp=gain_kp, kd=gain_kd)
            for n, gain_kp, gain_kd in zip(names, kp, kd)
        }
    cfg["application"]["policy"]["model_path"] = str(policy)
    cfg["dds"]["domain"] = 225
    cfg["telemetry"]["directory"] = str(output / "logs")
    (output / "logs").mkdir()
    cfg["robot_instance"] = "instance.json"
    # The model carries the mechanical position range from the URDF and the
    # physical velocity/torque requirements. Neither is guessed from run
    # safety limits: URDF limit velocity/effort are authoritative where
    # positive, and an explicit --model reference covers a bare URDF.
    joints = []
    for name, (velocity, torque) in zip(names, physical_limits):
        lower, upper = urdf_limits[name]
        joints.append(
            dict(
                name=name,
                position_min=lower,
                position_max=upper,
                velocity_limit=velocity,
                torque_limit=torque,
            )
        )
    model_document = dict(
        schema_version=1,
        model_id=model_id,
        revision=revision,
        units=dict(position="rad", velocity="rad_s", torque="Nm"),
        urdf_path="robot.urdf",
        imu_link=bundle["imu_body"],
        joints=joints,
    )
    simulation_document = dict(
        schema_version=1,
        engine=engine,
        engine_sha256=bundle["engine_sha256"],
        physics_dt_us=physics_dt,
        socket_directory=str(output / "run"),
        initial_base_position=bundle["initial_base_position"],
        initial_base_quaternion=bundle["initial_base_quaternion"],
        initial_joint_position=bundle["initial_joint_position"],
        model_path=path.name,
        asset_sha256=bundle["asset_sha256"],
        base_body=bundle["base_body"],
        imu_site=bundle["imu_site"],
        weld_name=bundle["weld_name"],
        joint_mapping=bundle["joint_mapping"],
        physics=dict(physics),
    )
    instance = dict(
        schema_version=1,
        robot_model="model.json",
        backend="sim",
        simulation="simulation.json",
    )
    manifest = bundle["manifest"]
    # The generated preparation copy must describe exactly the manifest profile;
    # drift here would make the run document claim physics it was not built from.
    if (
        simulation_document["physics"]
        != {
            key: value
            for key, value in manifest["physical_profile"].items()
            if key != "physics_dt_us"
        }
        or simulation_document["physics_dt_us"]
        != manifest["physical_profile"]["physics_dt_us"]
    ):
        raise ValueError("generated simulation physics differs from prepared manifest")
    (output / "model.json").write_text(json.dumps(model_document, indent=2) + "\n")
    (output / "instance.json").write_text(json.dumps(instance, indent=2) + "\n")
    (output / "simulation.json").write_text(
        json.dumps(simulation_document, indent=2) + "\n"
    )
    (output / "run.json").write_text(json.dumps(cfg, indent=2) + "\n")
    return output / "run.json"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "policy", "output", "run", "simulation"):
        p.add_argument("--" + name, required=True)
    p.add_argument("--metadata-python", default="python3")
    p.add_argument(
        "--model",
        help="existing model document used only for velocity/torque limits the URDF does not declare positively",
    )
    p.add_argument(
        "--initial-pose",
        help="JSON object (inline or file) overriding spawn joint angles only",
    )
    p.add_argument("--model-id", help="model identity; defaults to the URDF robot name")
    p.add_argument("--revision", default="1", help="model revision string")
    a = p.parse_args()
    print(
        prepare(
            a.urdf,
            a.policy,
            a.output,
            a.run,
            a.simulation,
            a.metadata_python,
            load_initial_pose(a.initial_pose),
            a.model_id,
            a.revision,
            a.model,
        )
    )


if __name__ == "__main__":
    main()
