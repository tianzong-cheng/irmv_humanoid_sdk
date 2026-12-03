"""Resolve the Bench robot description from a run configuration.

The model layer is the only declaration of the robot description: the run names
an instance, the instance names a model, and the model's top-level `urdf_path`
and `imu_link` are the pair the Bench pose view uses. Each relative reference
resolves against the file that declares it, so moving the run document never
rebases the instance, model or URDF.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path


class RunConfigError(ValueError):
    """The run configuration or one of the documents it names cannot be used."""


@dataclass(frozen=True)
class BenchModel:
    urdf: Path | None
    imu_link: str | None
    asset_root: Path | None = None


def _document(path: Path) -> dict:
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as error:
        raise RunConfigError(
            f"cannot read {path}: {error.strerror or error}"
        ) from error
    try:
        value = json.loads(text)
    except json.JSONDecodeError as error:
        raise RunConfigError(f"{path}: invalid JSON: {error.msg}") from error
    if not isinstance(value, dict):
        raise RunConfigError(f"{path}: expected a JSON object")
    return value


def _reference(document: dict, field: str, declaring: Path) -> Path:
    reference = document.get(field)
    if not isinstance(reference, str) or not reference:
        raise RunConfigError(f"{declaring}: expected {field}")
    return (declaring.parent / reference).resolve()


def _simulation_preparation(instance: dict, instance_path: Path) -> bool:
    """True when a Sim instance still names a conversion-on-launch profile.

    A prepared simulation layer owns `model_path`; only the preparation-only
    form declares no prepared model. An unreadable or malformed layer is not
    treated as preparation, so the asset root is never widened by accident.
    """
    if instance.get("backend") != "sim":
        return False
    reference = instance.get("simulation")
    if not isinstance(reference, str) or not reference:
        return False
    path = (instance_path.parent / reference).resolve()
    try:
        simulation = _document(path)
    except RunConfigError:
        return False
    return "model_path" not in simulation


def _declares_package_meshes(urdf: Path) -> bool:
    """True when the URDF names at least one `package://` mesh reference.

    The package root is the URDF directory's parent. The loader rejects a URDF
    above 4 MiB, so scanning only that prefix cannot miss one that loads.
    """
    try:
        with urdf.open("r", encoding="utf-8", errors="replace") as stream:
            return "package://" in stream.read(4 * 1024 * 1024)
    except OSError:
        return False


def resolve_bench_model(config: Path) -> BenchModel:
    """Return the model's Bench pair, or an empty pair when it declares none.

    The original Sim preparation source may live in `urdf/robot.urdf` and
    reference the sibling `meshes/` as `../meshes/...`. That conventional
    parent directory named `urdf` widens the asset root one level, matching the
    Sim converter. A URDF declaring `package://` meshes widens it to the
    package root as well. Neither widens to `/`; all other layouts keep the
    stricter per-URDF-directory root, and a prepared Sim run is not treated as
    a preparation source.
    """
    config = Path(config).resolve()
    run = _document(config)
    instance_path = _reference(run, "robot_instance", config)
    instance = _document(instance_path)
    model_path = _reference(instance, "robot_model", instance_path)
    model = _document(model_path)

    urdf_path = model.get("urdf_path")
    imu_link = model.get("imu_link")
    if urdf_path is None:
        if imu_link is not None:
            raise RunConfigError(f"{model_path}: imu_link requires urdf_path")
        return BenchModel(urdf=None, imu_link=None)
    if not isinstance(urdf_path, str) or not urdf_path:
        raise RunConfigError(f"{model_path}: expected urdf_path")
    if imu_link is not None and (not isinstance(imu_link, str) or not imu_link):
        raise RunConfigError(f"{model_path}: expected imu_link")
    urdf = (model_path.parent / urdf_path).resolve()
    if not urdf.is_file():
        raise RunConfigError(f"{model_path}: the URDF does not exist: {urdf}")
    asset_root = urdf.parent
    widen = (
        _simulation_preparation(instance, instance_path)
        and urdf.parent.name == "urdf"
    )
    if not widen:
        # A ROS description keeps the URDF in `urdf/` beside `meshes/`; its
        # package:// references resolve against the package root.
        widen = _declares_package_meshes(urdf)
    if widen:
        # Widen exactly that one level and never to `/`.
        candidate = urdf.parent.parent.resolve()
        if candidate.parent != candidate:
            asset_root = candidate
    if not urdf.is_relative_to(asset_root):
        raise RunConfigError(f"{model_path}: the URDF leaves its asset root")
    return BenchModel(urdf=urdf, imu_link=imu_link, asset_root=asset_root)


__all__ = ["BenchModel", "RunConfigError", "resolve_bench_model"]
