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

from prepare_simulation_asset import prepare_asset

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


def _resolve_policy(layers):
    application = layers.run.get("application")
    policy_config = application.get("policy") if isinstance(application, dict) else None
    policy_ref = (
        policy_config.get("model_path") if isinstance(policy_config, dict) else None
    )
    if not isinstance(policy_ref, str) or not policy_ref:
        raise ValueError(
            f"Sim launch requires application.policy.model_path: {layers.run_path}"
        )
    # The C++ loader keeps application.policy.model_path verbatim and the
    # application opens it from the inherited working directory. A private
    # snapshot is stored elsewhere, so pin that same meaning absolutely.
    policy = Path(policy_ref)
    if not policy.is_absolute():
        policy = Path.cwd() / policy
    policy = policy.resolve()
    if not policy.is_file():
        raise ValueError(f"policy does not exist: {policy}")
    return policy


@dataclass(frozen=True)
class LaunchSnapshot:
    directory: Path
    config: Path
    source_config: Path
    urdf: Path
    imu_link: str
    asset: dict | None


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
    directory = Path(tempfile.mkdtemp(prefix="irmv-sim-", dir="/tmp"))
    urdf, imu_link = description
    policy = _resolve_policy(layers)
    bundle = None
    if "model_path" in layers.simulation:
        # The launcher independently verifies the bound MJCF and engine.
        simulation = _document(layers.simulation_path)
        simulation["model_path"] = str(layers.simulation_model_path())
        simulation["socket_directory"] = str(directory / "run")
    else:
        if metadata_python is None:
            metadata_python = metadata_interpreter()
        bundle = converter(
            urdf,
            policy,
            directory / "asset",
            layers.simulation_path,
            metadata_python,
            reference_model=layers.model_path,
            imu_link=imu_link,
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
    model["urdf_path"] = str(urdf)
    instance = _document(layers.instance_path)
    instance["robot_model"] = "model.json"
    instance["simulation"] = "simulation.json"
    run = _document(layers.run_path)
    run["robot_instance"] = "instance.json"
    application = run.get("application")
    policy_config = application.get("policy") if isinstance(application, dict) else None
    if isinstance(policy_config, dict):
        policy_config["model_path"] = str(policy)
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
