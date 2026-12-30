"""Startup byte binding for explicit, movable MJCF dependency closures."""

import hashlib
import importlib.metadata
import json
import xml.etree.ElementTree as ET
from pathlib import Path


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def closure(model):
    """Attest a deliberately restricted, unambiguous MJCF file-resolution subset.

    Single-file models support root meshdir/texturedir. Includes support only
    same-directory XML with no compiler path settings anywhere. Global compiler
    inheritance, assetdir/strippath, nested models and alternate file attributes
    are rejected, never approximated with a different dependency's bytes.
    """
    model = Path(model).resolve()
    root = model.parent
    xmls = {}
    references = []
    compiler = None

    def contained(path):
        path = path.resolve()
        if not path.is_relative_to(root):
            raise ValueError("asset dependency escapes model directory")
        return path

    def unsupported(reason):
        raise ValueError("unsupported asset resolution: " + reason)

    def inspect(path):
        nonlocal compiler
        path = contained(path)
        if path in xmls:
            return
        if path.parent != root:
            unsupported("includes must share main XML directory")
        tree = ET.parse(path)
        xmls[path] = tree
        for node in tree.iter():
            if node.tag == "compiler":
                if path != model or node not in list(tree.getroot()):
                    unsupported("included or nested compiler settings")
                if compiler is not None:
                    unsupported("multiple compiler elements")
                compiler = node
                if "assetdir" in node.attrib or "strippath" in node.attrib:
                    unsupported("compiler assetdir/strippath")
            file_attributes = [key for key in node.attrib if key.startswith("file")]
            if not file_attributes:
                continue
            if file_attributes != ["file"] or node.tag not in (
                "include",
                "mesh",
                "texture",
            ):
                unsupported("file attributes on " + node.tag)
            if node.tag == "include":
                inspect(root / node.get("file"))
            else:
                references.append((node.tag, node.get("file")))

    inspect(model)
    if (
        len(xmls) > 1
        and compiler is not None
        and any(key in compiler.attrib for key in ("meshdir", "texturedir"))
    ):
        unsupported("compiler directory inheritance across includes")
    meshdir = compiler.get("meshdir", "") if compiler is not None else ""
    texturedir = compiler.get("texturedir", "") if compiler is not None else ""
    paths = set(xmls)
    for kind, name in references:
        paths.add(contained(root / (meshdir if kind == "mesh" else texturedir) / name))
    files = dict(
        sorted((path.relative_to(root).as_posix(), sha256(path)) for path in paths)
    )
    digest = hashlib.sha256(
        json.dumps(files, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()
    return dict(digest=digest, files=files)


def engine_identity(engine="mujoco_warp"):
    if engine == "mujoco_cpu":
        import mujoco

        # Bind the loaded native library, not just the wheel metadata. The
        # native executable checks its own linked library independently.
        versions = {"mujoco": mujoco.mj_versionString()}
        expected = {"mujoco": "3.9.0"}
        binding = dict(engine=engine, versions=versions, adapter="simulation_cpu/v1")
    elif engine == "mujoco_warp":
        expected = {"mujoco": "3.9.0", "mujoco-warp": "3.9.0", "warp-lang": "1.15.0"}
        versions = {name: importlib.metadata.version(name) for name in expected}
        # Keep the existing Warp binding byte-for-byte stable.
        binding = dict(
            versions=versions,
            adapter_sha256=sha256(Path(__file__).with_name("mujoco_warp_engine.py")),
        )
    else:
        raise ValueError("unsupported simulation engine: " + str(engine))
    if versions != expected:
        raise ValueError("unvalidated simulator versions: " + str(versions))
    return hashlib.sha256(
        json.dumps(binding, sort_keys=True).encode()
    ).hexdigest(), binding


def admit_initial_geometry(config, manifest):
    """Only the converter's admitted flat-floor stance is supported initially.

    A finite arbitrary base override is not geometric admission. A different
    stance needs explicit preparation/kinematic admission, never a hidden lift.
    """
    expected = manifest.get("initial_geometry")
    keys = (
        "initial_base_position",
        "initial_base_quaternion",
        "initial_joint_position",
    )
    if not expected or any(config.get(k) != expected.get(k) for k in keys):
        raise ValueError(
            "initial geometry differs from admitted prepared stance; re-prepare explicitly"
        )


def admit_engine_mapping(manifest, engine_config):
    """Compare ordered native engine axes with the prepared mapping attestation.

    Legacy manifests have no mapping field and keep their old behavior. A new
    shared-model manifest binds the exact order; equal lengths with swapped
    joint/actuator pairs are not admitted.
    """
    expected = manifest.get("engine_mapping")
    if expected is None:
        return
    if not isinstance(expected, list):
        raise ValueError("prepared engine mapping is malformed")
    joints = engine_config.get("joint_names")
    actuators = engine_config.get("actuator_names")
    if not isinstance(joints, list) or not isinstance(actuators, list):
        raise ValueError("engine mapping attestation has no normalized names")
    if len(expected) != len(joints) or len(joints) != len(actuators):
        raise ValueError("engine mapping attestation length mismatch")
    actual = []
    for index, entry in enumerate(expected):
        if not isinstance(entry, dict):
            raise ValueError("prepared engine mapping is malformed")
        joint = entry.get("joint")
        actuator = entry.get("actuator")
        if not isinstance(joint, str) or not isinstance(actuator, str):
            raise ValueError("prepared engine mapping is malformed")
        if joints[index] != joint or actuators[index] != actuator:
            raise ValueError("engine mapping attestation order mismatch")
        actual.append((joint, actuator))
    return actual


def verify_binding(normalized):
    selected = normalized["engine"]
    engine_digest, engine = engine_identity(selected)
    if normalized["engine_digest"] != engine_digest:
        raise ValueError("engine digest mismatch")
    model = Path(normalized["engine_config"]["model_path"])
    manifest = json.loads(model.with_suffix(".manifest.json").read_text())
    source = manifest.get("simulation_source")
    if source is not None or selected == "mujoco_cpu":
        if not isinstance(source, dict) or source.get("engine") != selected:
            raise ValueError("prepared engine differs from selected simulation engine")
    actual = closure(model)
    if "initial_base_position" in normalized["engine_config"]:
        if manifest.get("collision_support_version") != 1:
            raise ValueError(
                "obsolete collision support declaration; re-prepare explicitly"
            )
        admit_initial_geometry(normalized["engine_config"], manifest)
    if (
        actual != manifest["prepared_closure"]
        or actual["digest"] != normalized["asset_digest"]
    ):
        raise ValueError("asset closure digest mismatch")
    # Geometry is always bound. An empty effective policy path means no local
    # ONNX will run; it does not assert an external policy's byte identity.
    policy_path = normalized["policy_path"]
    policy_sha256 = None
    admitted = set()
    if policy_path != "":
        recorded = manifest.get("policy_sha256")
        if not isinstance(recorded, str) or not recorded:
            raise ValueError(
                "prepared asset records no policy; re-prepare with --policy to "
                "admit the selected local policy"
            )
        policy_sha256 = recorded
        admitted = {recorded, *manifest.get("policy_sha256_alternates", ())}
        if sha256(policy_path) not in admitted:
            raise ValueError("policy digest mismatch")
    admit_engine_mapping(manifest, normalized.get("engine_config", {}))
    return dict(
        engine=engine,
        asset=manifest,
        policy_sha256=policy_sha256,
        admitted_policy_sha256=sorted(admitted),
    )


def admit_policy_sha256(manifest, policy_sha256):
    """Admit the prepared policy and any exact profile policy byte digests."""
    recorded = manifest.get("policy_sha256")
    if not isinstance(recorded, str) or not recorded:
        raise ValueError("prepared manifest records no policy")
    admitted = {recorded}
    admitted.update(manifest.get("policy_sha256_alternates", ()))
    if policy_sha256 not in admitted:
        raise ValueError("policy digest mismatch")


def verify_preparation(simulation, simulation_path):
    """Check the optional preparation physics against the prepared manifest.

    The runtime deliberately ignores preparation fields for control.  A
    prepared simulation document may carry the physical profile it was built
    from; that copy must still match the manifest beside the compiled XML, or
    the document would silently describe a different robot than the asset.
    """
    if "physics" not in simulation:
        return
    physics = simulation["physics"]
    if not isinstance(physics, dict):
        raise ValueError("simulation physics must be an object")
    if "physics_dt_us" in physics:
        raise ValueError("physics_dt_us belongs at the simulation top level")
    model_ref = simulation.get("model_path")
    if not isinstance(model_ref, str) or not model_ref:
        raise ValueError("simulation must declare a non-empty model_path")
    model = Path(model_ref)
    if not model.is_absolute():
        model = Path(simulation_path).parent / model
    # Match the C++ asset path canonicalization: a symlinked XML is attested
    # and described by the manifest beside its resolved target.
    model = model.resolve()
    manifest_path = model.with_suffix(".manifest.json")
    manifest = json.loads(manifest_path.read_text())
    profile = manifest.get("physical_profile")
    if not isinstance(profile, dict):
        raise ValueError("prepared manifest has no physical profile")
    expected = {key: value for key, value in profile.items() if key != "physics_dt_us"}
    if physics != expected:
        raise ValueError(
            "simulation physics differs from the prepared manifest; re-prepare explicitly"
        )
    if simulation.get("physics_dt_us") != profile.get("physics_dt_us"):
        raise ValueError(
            "simulation physics_dt_us differs from the prepared manifest; re-prepare explicitly"
        )


def binary_stl(data):
    """Preserve triangle coordinates/normals; convert ASCII STL to binary storage."""
    import re
    import struct

    if len(data) >= 84 and 84 + 50 * struct.unpack_from("<I", data, 80)[0] == len(data):
        return data
    text = data.decode("ascii")
    triangles = re.findall(
        r"facet\s+normal\s+([^\n]+)\s+outer\s+loop\s+(.*?)endloop\s+endfacet",
        text,
        re.S,
    )
    if not triangles:
        raise ValueError("unsupported STL encoding")
    output = bytearray(b"IRMV explicit ASCII to binary STL".ljust(80, b"\0"))
    output.extend(struct.pack("<I", len(triangles)))
    for normal, vertices in triangles:
        values = [float(v) for v in normal.split()]
        for row in re.findall(r"vertex\s+([^\n]+)", vertices):
            values.extend(float(v) for v in row.split())
        if len(values) != 12:
            raise ValueError("invalid STL triangle")
        output.extend(struct.pack("<12fH", *values, 0))
    return bytes(output)


def stl_obj(data):
    """Lossless binary32 vertex conversion; avoids MuJoCo's 200k STL face cap."""
    import struct

    data = binary_stl(data)
    vertices = {}
    faces = []
    for start in range(84, len(data), 50):
        values = struct.unpack_from("<12fH", data, start)
        face = []
        for offset in (3, 6, 9):
            vertex = values[offset : offset + 3]
            if vertex not in vertices:
                vertices[vertex] = len(vertices) + 1
            face.append(vertices[vertex])
        faces.append(face)
    lines = ["v " + " ".join(format(x, ".9g") for x in v) for v in vertices]
    lines.extend("f " + " ".join(map(str, f)) for f in faces)
    return "\n".join(lines) + "\n"


def collision_support_z(kind, size, rotation, position, vertices=()):
    """Lowest world-z point of one compiled collision geom at a given pose.

    Primitive geoms have no mesh data id, so measuring their support from a
    mesh array binds them to whichever mesh happens to be last. `size` follows
    MuJoCo: box half-extents, cylinder radius/half-length, sphere radius.
    `rotation` is the row-major 3x3 world orientation; mesh `vertices` are in
    the geom frame.
    """
    import math

    row = rotation[2]
    z = position[2]
    if kind == "mesh":
        if len(vertices) == 0:
            raise ValueError("mesh collision geom has no vertices")
        return float(min(z + sum(row[k] * v[k] for k in range(3)) for v in vertices))
    if kind == "box":
        return float(z - sum(abs(row[k]) * size[k] for k in range(3)))
    if kind == "cylinder":
        axis_z = row[2]
        return float(
            z
            - abs(axis_z) * size[1]
            - size[0] * math.sqrt(max(0.0, 1.0 - axis_z * axis_z))
        )
    if kind == "sphere":
        return float(z - size[0])
    raise ValueError("unsupported collision support geometry: " + str(kind))
