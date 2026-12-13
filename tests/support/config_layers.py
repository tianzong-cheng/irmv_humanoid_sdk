"""Helpers for tests that move a layered run configuration into a workspace.

A run names its robot instance by a relative file name, the instance names its
robot model the same way, and a Sim instance names its simulation document the
same way, so a test that copies or rewrites the run must carry every referenced
file along. Everything here keeps those references relative and resolves them
against the declaring file, exactly as the runtime does.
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


def resolve_instance(config_path: Path) -> dict:
    """The instance layer reached from a run."""

    config_path = Path(config_path)
    run = load_json(config_path)
    return load_json(config_path.parent / run["robot_instance"])


def resolve_model(config_path: Path) -> dict:
    """The model layer reached from a run through its instance."""

    config_path = Path(config_path)
    instance = resolve_instance(config_path)
    return load_json(config_path.parent / instance["robot_model"])


def resolve_simulation(config_path: Path) -> dict | None:
    """The simulation layer reached from a run through its instance."""

    config_path = Path(config_path)
    instance = resolve_instance(config_path)
    name = instance.get("simulation")
    if not isinstance(name, str):
        return None
    return load_json(config_path.parent / name)


def _copy_reference(base: Path, destination: Path, name: str | None) -> None:
    if not name:
        return
    if Path(name).is_absolute():
        # An absolute reference already names its file wherever it is read.
        return
    source = Path(base) / name
    target = Path(destination) / name
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.exists():
        shutil.copyfile(source, target)
    document = load_json(source)
    _copy_reference(source.parent, destination, document.get("robot_model"))
    simulation = document.get("simulation")
    if isinstance(simulation, str):
        _copy_reference(source.parent, destination, simulation)


def write_deployment(
    source_config: Path, target: Path, document: dict | None = None
) -> dict:
    """Writes `document` (or the source document) to `target` with its layers.

    The referenced instance, model and simulation document are copied under
    their original relative names next to the target, so the document keeps
    describing the same run wherever it is installed.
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
    run: dict,
    model: dict,
    instance: dict,
    simulation: dict | None = None,
) -> dict:
    """Writes all layers of a generated run under one prefix.

    The run's `robot_instance`, the instance's `robot_model` and (when a
    simulation document is given) the instance's `simulation` are rewritten to
    the generated file names; every other field is left alone.
    """

    target_config = Path(target_config)
    prefix = target_config.name
    model_name = prefix + ".model.json"
    instance_name = prefix + ".instance.json"
    simulation_name = prefix + ".simulation.json"
    run = json.loads(json.dumps(run))
    instance = json.loads(json.dumps(instance))
    run["robot_instance"] = instance_name
    instance["robot_model"] = model_name
    write_json(target_config.parent / model_name, model)
    if instance.get("backend") in ("real", "sim"):
        run.pop("backend", None)
    if simulation is not None:
        instance["simulation"] = simulation_name
        write_json(target_config.parent / simulation_name, simulation)
    elif isinstance(instance.get("simulation"), dict):
        raise ValueError(
            "a Sim instance must reference a simulation file; pass the "
            "document as the `simulation` argument"
        )
    write_json(target_config.parent / instance_name, instance)
    write_json(target_config, run)
    return run
