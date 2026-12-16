#!/usr/bin/env python3
"""Explicit URDF -> free-base MuJoCo asset preparation; never edits source assets.

Run in the pinned simulation Python. Output must be a new ignored build
directory; it receives the built asset and its manifest. When --run is given it
also receives the four generated run layers: run.json, instance.json,
model.json and simulation.json.
--model is the model document that supplies the engine joint order, joint names
and velocity/torque limits; the URDF supplies position limits and geometry. Its
movable-joint name set must exactly match the model's joints.
--run is the run-layer template (runtime, application, input, telemetry, dds);
--simulation is the preparation input (schema_version, engine, physics_dt_us and
the physical profile in physics).
--policy is optional provenance: when given, its sha256 is recorded in the
manifest and its action joint set is verified against the model. Conversion
never reads a policy graph and needs no ONNX reader otherwise.
--initial-pose optionally overrides the spawn stance. The preparation profile
may also declare an initial_pose object mapping every controlled joint name
to a finite radian angle; an explicit argument overrides that profile entry.
By default every controlled joint starts at 0.0 rad (the URDF zero).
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


def initial_stance(names, movable, initial_pose=None):
    """Return the prepared stance in engine-joint order.

    Every controlled joint starts at 0.0 rad (the URDF zero) unless an explicit
    stance supplies every angle. All spawn angles must be finite and within
    URDF limits.
    """
    if initial_pose is None:
        initial_pose = dict.fromkeys(names, 0.0)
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


def _model_document(reference_model):
    """The model document that fixes engine joint order, names and limits."""
    if reference_model is None:
        raise ValueError("preparation requires a model document; pass --model")
    document = json.loads(Path(reference_model).read_text())
    if document.get("schema_version") != 1:
        raise ValueError("--model must declare schema_version 1")
    joints = document.get("joints")
    if not isinstance(joints, list) or not joints:
        raise ValueError("--model must declare a non-empty joints list")
    names = []
    for joint in joints:
        name = joint.get("name") if isinstance(joint, dict) else None
        if not isinstance(name, str) or not name:
            raise ValueError("--model joints must each declare a non-empty name")
        names.append(name)
    if len(set(names)) != len(names):
        raise ValueError("--model joints must have unique names")
    return document


def _engine_joint_order(document):
    """Native engine order is exactly the model document's logical joint order."""
    return [joint["name"] for joint in document["joints"]]


def _model_limits(names, document):
    """Velocity/torque limits are authoritative in the model document."""
    by_name = {joint["name"]: joint for joint in document["joints"]}
    limits = []
    for name in names:
        joint = by_name[name]
        velocity = _positive(joint.get("velocity_limit"))
        torque = _positive(joint.get("torque_limit"))
        if velocity is None or torque is None:
            raise ValueError(
                f"--model joint {name} lacks a positive velocity_limit/torque_limit"
            )
        limits.append((velocity, torque))
    return limits


def _policy_contract(policy, document, metadata_python):
    """Verify optional ONNX provenance against the model's joint set.

    The policy graph is never a conversion input. When supplied, its frozen
    deployment contract must name exactly the model's joints; its digest is
    recorded in the manifest by the caller.
    """
    contract = json.loads(
        subprocess.check_output(
            [
                metadata_python or "python3",
                "-c",
                'import onnx,sys; m=onnx.load(sys.argv[1]); print(next(p.value for p in m.metadata_props if p.key=="irmv.deployment"))',
                str(policy),
            ],
            text=True,
            timeout=30,
        )
    )
    action = contract.get("action") if isinstance(contract, dict) else None
    named = action.get("joints") if isinstance(action, dict) else None
    if not isinstance(named, list) or not all(isinstance(n, str) for n in named):
        raise ValueError("policy contract declares no action joint names")
    model_names = set(_engine_joint_order(document))
    if set(named) != model_names:
        raise ValueError(
            "policy action joints differ from the model joints: "
            f"missing={sorted(model_names - set(named))}, "
            f"extra={sorted(set(named) - model_names)}"
        )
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
    if "initial_pose" in source and not isinstance(source["initial_pose"], dict):
        raise ValueError("simulation initial_pose must be a joint-name to angle object")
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


def _shared_engine_mapping(document, engine_names):
    """Attest the converter's ordered engine axes for a shared binding model.

    Ordinary assets carry no mapping field. A shared model's prepared manifest
    binds the exact ordered joint/actuator names the converter emitted so a
    reordered configuration cannot reuse the same closure and stance.
    """
    if not document.get("parallel_bindings"):
        return None
    return [dict(joint=name, actuator=name) for name in engine_names]


def _prepare_asset(
    urdf,
    output,
    source,
    document,
    initial_pose=None,
    imu_link=None,
    policy=None,
    policy_sources=(),
):
    """Convert one URDF into a private MJCF bundle and write its manifest.

    The model document fixes the engine joint order and velocity/torque limits.
    The free base is the URDF root link, never a fixed name. The IMU site is
    mounted at the origin and identity orientation of the model-declared link,
    so its body axes are exactly that link's axes.
    """
    import mujoco as mj

    engine_names = _engine_joint_order(document)
    tree = ET.parse(urdf)
    root = tree.getroot()
    movable = {
        j.get("name"): j for j in root.findall("joint") if j.get("type") != "fixed"
    }
    if set(movable) != set(engine_names) or any(
        j.get("type") != "revolute" for j in movable.values()
    ):
        raise ValueError("URDF movable joints must exactly match the model joints")
    links = {link.get("name") for link in root.findall("link")}
    if imu_link is not None and imu_link not in links:
        raise ValueError("IMU link is not in the URDF: " + str(imu_link))
    model_id = root.get("name") or urdf.stem
    q = initial_stance(engine_names, movable, initial_pose)
    # Fail closed before creating any output: the model document is the
    # authoritative source of physical velocity/torque requirements.
    physical_limits = _model_limits(engine_names, document)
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
    # A URDF may carry its own MuJoCo extension element (compiler hints). The
    # converted scene needs exactly one, with the converter's compiler choice,
    # so replace any supplied extension instead of appending a second element
    # the MuJoCo XML parser rejects as repeated.
    for existing in root.findall("mujoco"):
        root.remove(existing)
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
    engine_mapping = _shared_engine_mapping(document, engine_names)
    manifest = dict(
        source_urdf_sha256=sha256(urdf),
        source_dependencies=dict(sorted(sources.items())),
        source_closure_digest=hashlib.sha256(
            json.dumps(sources, sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest(),
        historical_training_mesh_bytes_attested=False,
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
    if policy is not None:
        primary_policy_digest = sha256(policy)
        manifest["policy_sha256"] = primary_policy_digest
        alternate_policy_digests = sorted(
            {
                sha256(path)
                for path in policy_sources
                if Path(path).is_file() and Path(path).resolve() != Path(policy)
            }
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
    output,
    simulation,
    reference_model,
    initial_pose=None,
    imu_link=None,
    policy=None,
    metadata_python=None,
    policy_sources=None,
):
    """Build only the prepared XML closure for a Sim launch.

    Unlike `prepare`, this writes no run, instance or model layer: a launch
    preserves the operator's configured deployment and canonical model.
    """
    urdf, output = Path(urdf).resolve(), Path(output).resolve()
    document = _model_document(reference_model)
    if policy is not None:
        policy = Path(policy).resolve()
        _policy_contract(policy, document, metadata_python)
    source, _, _, _, _ = _preparation_source(simulation)
    if initial_pose is None:
        initial_pose = source.get("initial_pose")
    return _prepare_asset(
        urdf,
        output,
        source,
        document,
        initial_pose,
        imu_link,
        policy,
        policy_sources or (),
    )


def prepare(
    urdf,
    output,
    run,
    simulation,
    reference_model,
    initial_pose=None,
    model_id=None,
    revision=None,
    policy=None,
    metadata_python=None,
):
    """Generate the four run layers beside an explicitly prepared asset.

    The model layer remains the operator's canonical description: only the
    joint position ranges come from the URDF, while the model document supplies
    joint order, names and velocity/torque limits. The policy is optional
    provenance, never a source of generated configuration.
    """
    urdf, output = Path(urdf).resolve(), Path(output).resolve()
    document = _model_document(reference_model)
    if policy is not None:
        policy = Path(policy).resolve()
        _policy_contract(policy, document, metadata_python)
    source, engine, physics, physics_dt, _ = _preparation_source(simulation)
    if initial_pose is None:
        initial_pose = source.get("initial_pose")
    cfg = json.loads(Path(run).read_text())
    if cfg.get("schema_version") != 1:
        raise ValueError("run template requires schema_version 1")
    if "robot" in cfg:
        raise ValueError(
            "run template uses the retired single-file robot object; "
            "migrate it to the run/instance/model layers"
        )
    if cfg.get("backend") == "fake":
        del cfg["backend"]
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
    names = _engine_joint_order(document)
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
        output,
        source,
        document,
        initial_pose,
        None,
        policy,
        _profile_policy_paths(cfg, Path(run)) if policy is not None else (),
    )
    model_id = model_id or document.get("model_id") or bundle["model_id"]
    names = bundle["names"]
    physical_limits = bundle["physical_limits"]
    revision = revision or document.get("revision") or "1"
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
        init["target_position"] = dict.fromkeys(names, 0.0)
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
        raise ValueError(
            "run template must declare application.initialization.gains "
            "for every model joint"
        )
    if policy is not None:
        cfg["application"]["policy"]["model_path"] = str(policy)
    cfg["dds"]["domain"] = 225
    cfg["telemetry"]["directory"] = str(output / "logs")
    (output / "logs").mkdir()
    cfg["robot_instance"] = "instance.json"
    # SDK position limits come from the input model; URDF limits apply to
    # the separately prepared physics model.
    model_joints = {joint["name"]: joint for joint in document["joints"]}
    joints = []
    for name, (velocity, torque) in zip(names, physical_limits):
        joint = model_joints[name]
        joints.append(
            dict(
                name=name,
                position_min=joint["position_min"],
                position_max=joint["position_max"],
                velocity_limit=velocity,
                torque_limit=torque,
            )
        )
    model_document = dict(
        schema_version=1,
        model_id=model_id,
        revision=revision,
        units=document.get(
            "units", dict(position="rad", velocity="rad_s", torque="Nm")
        ),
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
    p.add_argument("--urdf", required=True)
    p.add_argument("--output", required=True)
    p.add_argument("--simulation", required=True)
    p.add_argument(
        "--model",
        required=True,
        help="model document supplying joint order, names and SDK limits",
    )
    p.add_argument(
        "--run",
        help="run-layer template; omit to write only the prepared asset and manifest",
    )
    p.add_argument(
        "--policy",
        help="optional ONNX policy attested as provenance (sha256 + joint set)",
    )
    p.add_argument(
        "--metadata-python",
        help="interpreter able to read --policy metadata; only used with --policy",
    )
    p.add_argument(
        "--initial-pose",
        help="JSON object (inline or file) overriding spawn joint angles only; "
        "takes precedence over simulation.json initial_pose",
    )
    p.add_argument("--model-id", help="model identity; defaults to the model document")
    p.add_argument("--revision", help="model revision; defaults to the model document")
    a = p.parse_args()
    initial_pose = load_initial_pose(a.initial_pose)
    if a.run:
        print(
            prepare(
                a.urdf,
                a.output,
                a.run,
                a.simulation,
                a.model,
                initial_pose,
                a.model_id,
                a.revision,
                a.policy,
                a.metadata_python,
            )
        )
    else:
        print(
            prepare_asset(
                a.urdf,
                a.output,
                a.simulation,
                a.model,
                initial_pose,
                policy=a.policy,
                metadata_python=a.metadata_python,
            )
        )


if __name__ == "__main__":
    main()
