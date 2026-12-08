"""Build the private Sim snapshot selected by a model-declared URDF.

The model layer is the only source of the robot description. When it declares
`urdf_path` and `imu_link`, each launch converts that URDF once into a fresh
private directory, writes the prepared XML bundle and its manifest, and copies
the operator's run/instance/model layers into that directory with only their
cross-file references rebased. The configured deployment, gains, names and
limits are preserved, never regenerated from the policy or URDF.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

from prepare_simulation_asset import _profile_policy_paths, prepare_asset

from .layers import resolve


class JsonNumber:
    """A JSON number token kept verbatim so the C++ loader sees its exact text."""

    def __init__(self, token):
        self.token = token


def snapshot_json(value):
    if isinstance(value, JsonNumber):
        return value.token
    if isinstance(value, dict):
        return (
            "{"
            + ",".join(
                json.dumps(key) + ":" + snapshot_json(item)
                for key, item in value.items()
            )
            + "}"
        )
    if isinstance(value, list):
        return "[" + ",".join(map(snapshot_json, value)) + "]"
    return json.dumps(value)


def _document(path):
    return json.loads(Path(path).read_text(encoding="utf-8"), parse_float=JsonNumber)


def model_description(layers):
    """The model's `(urdf, imu_link)` pair, or None when it declares neither."""
    model = layers.model
    urdf_ref = model.get("urdf_path")
    imu_link = model.get("imu_link")
    if urdf_ref is None and imu_link is None:
        return None
    if not isinstance(urdf_ref, str) or not urdf_ref:
        raise ValueError(
            f"robot model urdf_path must be a non-empty string: {layers.model_path}"
        )
    if not isinstance(imu_link, str) or not imu_link:
        raise ValueError(
            f"robot model imu_link must be declared with urdf_path: {layers.model_path}"
        )
    urdf = (layers.model_path.parent / urdf_ref).resolve()
    if not urdf.is_file():
        raise ValueError(f"robot model URDF does not exist: {urdf}")
    return urdf, imu_link


def metadata_interpreter():
    """First available interpreter that can read the policy's ONNX metadata.

    The pinned simulation interpreter runs the conversion but does not carry
    ONNX. The operator may name the reader explicitly; otherwise probe the
    launch interpreter and the platform `python3`, exactly like the
    `prepare_simulation_asset.py --metadata-python` default.
    """

    def usable(candidate):
        try:
            probe = subprocess.run(
                [candidate, "-c", "import onnx"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=30,
            )
        except (OSError, subprocess.SubprocessError):
            return False
        return probe.returncode == 0

    explicit = os.environ.get("IRMV_ONNX_PYTHON")
    if explicit:
        if not usable(explicit):
            raise RuntimeError("IRMV_ONNX_PYTHON cannot import onnx: " + explicit)
        return explicit
    for candidate in (sys.executable, shutil.which("python3")):
        if candidate and usable(candidate):
            return candidate
    raise RuntimeError(
        "no Python interpreter with onnx was found; "
        "set IRMV_ONNX_PYTHON to the policy metadata reader"
    )


def _policy_config(document):
    application = document.get("application")
    return application.get("policy") if isinstance(application, dict) else None


def _policy_reference(run_path, policy_config):
    policy_ref = (
        policy_config.get("model_path") if isinstance(policy_config, dict) else None
    )
    if not isinstance(policy_ref, str) or not policy_ref:
        return None
    # The C++ loader resolves a relative policy path against the run document.
    # A private snapshot is stored elsewhere, so pin that same meaning
    # absolutely before the snapshot's run layer names it.
    policy = Path(policy_ref)
    if not policy.is_absolute():
        policy = run_path.parent / policy
    return policy.resolve()


def _resolve_policy_config(run_path, policy_config):
    policy = _policy_reference(run_path, policy_config)
    if policy is None:
        raise ValueError(
            f"Sim launch requires application.policy.model_path: {run_path}"
        )
    if not policy.is_file():
        raise ValueError(f"policy does not exist: {policy}")
    return policy


def _selected_profile(layers):
    """The profile the C++ loader would apply, matching its exact-selection rule.

    The all-logical base layout consults no profile; any other selection must
    name one exact profile or the loader rejects the run.
    """
    selection = layers.run.get("parallel_control_space")
    if not isinstance(selection, dict) or not selection:
        return None
    if all(value == "logical_joint" for value in selection.values()):
        return None
    # A run without the optional profiles array is valid: the C++ loader
    # returns the base document unchanged before it looks for a match.
    if "parallel_control_profiles" not in layers.run:
        return None
    profiles = layers.run.get("parallel_control_profiles")
    if isinstance(profiles, list):
        for profile in profiles:
            if isinstance(profile, dict) and profile.get("selection") == selection:
                return profile
    raise ValueError(
        "parallel_control_profiles: no profile declares an exact match for "
        "parallel_control_space"
    )


def _effective_policy_config(layers):
    profile = _selected_profile(layers)
    if profile is not None:
        overrides = profile.get("overrides")
        application = (
            overrides.get("application") if isinstance(overrides, dict) else None
        )
        # A profile replaces the whole policy section when it names it; an
        # omitted section keeps the base policy.
        if isinstance(application, dict) and "policy" in application:
            return application.get("policy")
    return _policy_config(layers.run)


def _resolve_policy(layers):
    return _resolve_policy_config(layers.run_path, _policy_config(layers.run))


def _effective_policy(layers):
    return _resolve_policy_config(layers.run_path, _effective_policy_config(layers))


def _rebase_profile_policy_paths(run, run_path):
    """Make every provisioned profile policy path mean the original run file.

    The private snapshot stores its run document in a new directory. C++ resolves
    an unchanged relative profile path against that new directory, so rebase
    each exact profile policy path before writing the snapshot.
    """
    profiles = run.get("parallel_control_profiles")
    if not isinstance(profiles, list):
        return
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
        policy["model_path"] = str(path.resolve())


@dataclass(frozen=True)
class LaunchSnapshot:
    directory: Path
    config: Path
    source_config: Path
    urdf: Path
    imu_link: str
    asset: dict | None


def require_socket_parallel_channels(simulation):
    """The shipped socket adapter supplies logical feedback and torque only.

    An explicit prepared simulation may not be rewritten to look compatible.
    Reject an unsupported declaration before staging or normalization; a
    future in-process adapter remains outside this launch path.
    """
    channels = simulation.get("parallel_channels")
    if channels is None:
        return
    if not isinstance(channels, dict):
        raise ValueError("simulation parallel_channels must be an object")
    for name, entry in channels.items():
        if not isinstance(entry, dict):
            raise ValueError("simulation parallel_channels entry must be an object")
        if entry.get("feedback") != ["logical_joint"] or entry.get("torque") != (
            "logical_joint"
        ):
            raise ValueError(
                f"simulation socket adapter supplies logical feedback and torque "
                f"only: {name}"
            )


def prepare_snapshot(config, metadata_python=None, converter=prepare_asset):
    """Stage a fresh run, reusing an already bound asset when present.

    An explicitly prepared model's display URDF is not a conversion input.
    Legacy configurations without a model description remain untouched.
    """
    layers = resolve(config)
    description = model_description(layers)
    if description is None:
        return None
    if layers.backend != "sim":
        raise ValueError("a model-declared URDF is only converted for the Sim backend")
    prepared = "model_path" in layers.simulation
    if prepared:
        # Validate an explicit prepared declaration before creating any staged
        # run. It must never be silently replaced by inferred channels.
        require_socket_parallel_channels(layers.simulation)
    converted = not prepared
    directory = Path(tempfile.mkdtemp(prefix="irmv-sim-", dir="/tmp"))
    urdf, imu_link = description
    # A prepared asset only needs the policy the selected profile will load; a
    # conversion must attest the logical base policy in its manifest.
    policy = _effective_policy(layers) if prepared else _resolve_policy(layers)
    base_policy = _policy_reference(layers.run_path, _policy_config(layers.run))
    bundle = None
    if prepared:
        # The launcher independently verifies the bound MJCF and engine.
        simulation = _document(layers.simulation_path)
        simulation["model_path"] = str(layers.simulation_model_path())
        simulation["socket_directory"] = str(directory / "run")
    else:
        if metadata_python is None:
            metadata_python = metadata_interpreter()
        options = {}
        if converter is prepare_asset:
            # Bind exact policy bytes of every provisioned selection that uses
            # this shared asset, not only the payload that happened to prepare
            # it. Non-default converters keep their existing call contract.
            options["policy_sources"] = _profile_policy_paths(
                layers.run, layers.run_path
            )
        bundle = converter(
            urdf,
            policy,
            directory / "asset",
            layers.simulation_path,
            metadata_python,
            reference_model=layers.model_path,
            imu_link=imu_link,
            **options,
        )
        source = bundle["source"]
        simulation = dict(
            schema_version=1,
            engine=source["engine"],
            engine_sha256=bundle["engine_sha256"],
            physics_dt_us=source["physics_dt_us"],
            socket_directory=str(directory / "run"),
            model_path="asset/robot.xml",
            asset_sha256=bundle["asset_sha256"],
            base_body=bundle["base_body"],
            imu_site=bundle["imu_site"],
            weld_name=bundle["weld_name"],
            initial_base_position=bundle["initial_base_position"],
            initial_base_quaternion=bundle["initial_base_quaternion"],
            initial_joint_position=bundle["initial_joint_position"],
            joint_mapping=bundle["joint_mapping"],
            physics=dict(source["physics"]),
        )
        for key in ("host_startup_timeout_us", "host_phase_timeout_us"):
            if key in layers.simulation:
                simulation[key] = layers.simulation[key]
    model = _document(layers.model_path)
    bindings = model.get("parallel_bindings")
    if converted and isinstance(bindings, list) and bindings:
        # Only a converter-created asset gets inferred socket capabilities. An
        # already-prepared document keeps exactly what its author declared.
        simulation["parallel_channels"] = {
            binding["name"]: {
                "feedback": ["logical_joint"],
                "torque": "logical_joint",
            }
            for binding in bindings
        }
    require_socket_parallel_channels(simulation)
    model["urdf_path"] = str(urdf)
    instance = _document(layers.instance_path)
    instance["robot_model"] = "model.json"
    instance["simulation"] = "simulation.json"
    run = _document(layers.run_path)
    _rebase_profile_policy_paths(run, layers.run_path)
    run["robot_instance"] = "instance.json"
    application = run.get("application")
    policy_config = application.get("policy") if isinstance(application, dict) else None
    if isinstance(policy_config, dict) and base_policy is not None:
        policy_config["model_path"] = str(base_policy)
    (directory / "model.json").write_text(snapshot_json(model), encoding="utf-8")
    (directory / "instance.json").write_text(snapshot_json(instance), encoding="utf-8")
    (directory / "simulation.json").write_text(
        snapshot_json(simulation), encoding="utf-8"
    )
    snapshot = directory / "run.json"
    snapshot.write_text(snapshot_json(run), encoding="utf-8")
    return LaunchSnapshot(
        directory=directory,
        config=snapshot,
        source_config=Path(config).resolve(),
        urdf=urdf,
        imu_link=imu_link,
        asset=bundle,
    )


__all__ = [
    "JsonNumber",
    "LaunchSnapshot",
    "metadata_interpreter",
    "model_description",
    "prepare_snapshot",
    "snapshot_json",
]
