"""Helpers for tests that move a three-layer deployment into a workspace.

A deployment references its robot instance by a relative file name, and the
instance references its robot model the same way, so a test that copies or
rewrites the deployment must carry both referenced files along. Everything here
keeps those references relative and resolves them against the declaring file,
exactly as the runtime does.
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path


def load_json(path: Path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write_json(path: Path, document: dict) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")


def resolve_model(config_path: Path) -> dict:
    """The model layer reached from a deployment through its instance."""

    config_path = Path(config_path)
    deployment = load_json(config_path)
    instance = load_json(config_path.parent / deployment["robot_instance"])
    return load_json(config_path.parent / instance["robot_model"])


def _copy_reference(base: Path, destination: Path, name: str | None) -> None:
    if not name:
        return
    source = Path(base) / name
    target = Path(destination) / name
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.exists():
        shutil.copyfile(source, target)
    document = load_json(source)
    _copy_reference(source.parent, destination, document.get("robot_model"))


def write_deployment(
    source_config: Path, target: Path, document: dict | None = None
) -> dict:
    """Writes `document` (or the source document) to `target` with its layers.

    The referenced instance and model are copied under their original relative
    names next to the target, so the document keeps describing the same robot
    wherever it is installed.
    """

    source_config = Path(source_config)
    target = Path(target)
    if document is None:
        document = load_json(source_config)
    _copy_reference(source_config.parent, target.parent, document.get("robot_instance"))
    write_json(target, document)
    return document


def write_robot(
    target_config: Path,
    deployment: dict,
    model: dict,
    instance: dict,
) -> dict:
    """Writes all three layers of a generated deployment under one prefix.

    The deployment's `robot_instance` and the instance's `robot_model` are
    rewritten to the generated file names; every other field is left alone.
    """

    target_config = Path(target_config)
    prefix = target_config.name
    model_name = prefix + ".model.json"
    instance_name = prefix + ".instance.json"
    deployment = json.loads(json.dumps(deployment))
    instance = json.loads(json.dumps(instance))
    deployment["robot_instance"] = instance_name
    instance["robot_model"] = model_name
    write_json(target_config.parent / model_name, model)
    write_json(target_config.parent / instance_name, instance)
    write_json(target_config, deployment)
    return deployment
