"""Read the four declarative robot layers for standalone Python consumers.

The C++ SDK loader owns validation, limit intersection and configuration
identity.  This module only follows the same explicit references for offline
tools that need raw model, instance or simulation data (for example evidence
evaluation).  It never merges layers and never accepts the retired single-file
layout.  The selected simulation document names the MuJoCo XML relative to itself.
"""

import json
from dataclasses import dataclass
from pathlib import Path


class LayerError(ValueError):
    """A configuration layer is missing, malformed or still single-file."""


@dataclass(frozen=True)
class Layers:
    """The four documents and the paths that declared them."""

    run_path: Path
    run: dict
    instance_path: Path
    instance: dict
    model_path: Path
    model: dict
    simulation_path: Path | None
    simulation: dict

    backend: str

    def joint_names(self) -> tuple[str, ...]:
        """Native engine logical order, independent of the policy layout."""
        return tuple(joint["name"] for joint in self.model["joints"])

    def parallel_bindings(self) -> list[dict]:
        value = self.model.get("parallel_bindings")
        return value if isinstance(value, list) else []

    def active_joint_names(self) -> tuple[str, ...]:
        """SDK policy layout: binding sides substituted by the selected names.

        Engine evidence and the prepared initial stance stay in `joint_names`.
        SDK exports, run safety maps and policy contracts use this active order.
        """
        selection = self.run.get("parallel_control_space")
        if not isinstance(selection, dict):
            selection = {}
        side = {}
        for binding in self.parallel_bindings():
            name = binding.get("name")
            logical = binding.get("logical_joints")
            actuators = binding.get("actuators")
            if not isinstance(logical, list) or not isinstance(actuators, list):
                continue
            direct = selection.get(name) == "direct_motor"
            for index, logical_name in enumerate(logical):
                if index < len(actuators):
                    side[logical_name] = actuators[index] if direct else logical_name
        return tuple(
            side.get(joint["name"], joint["name"]) for joint in self.model["joints"]
        )

    def joint_position_bounds(self) -> list[dict]:
        """Effective position bounds for a C++-validated Sim run."""
        overrides = self.run.get("joint_position_limits", {})
        bounds = []
        for joint in self.model["joints"]:
            name = joint["name"]
            override = overrides.get(name)
            bounds.append(
                dict(
                    name=name,
                    position_min=joint["position_min"]
                    if override is None
                    else override["min"],
                    position_max=joint["position_max"]
                    if override is None
                    else override["max"],
                )
            )
        return bounds

    def simulation_model_path(self) -> Path:
        """The MuJoCo XML, resolved from the simulation document's directory."""
        if self.simulation_path is None:
            raise LayerError("run has no simulation layer")
        value = self.simulation.get("model_path")
        if not isinstance(value, str) or not value:
            raise LayerError(
                f"simulation file must declare a non-empty model_path: {self.simulation_path}"
            )
        path = Path(value)
        if not path.is_absolute():
            path = self.simulation_path.parent / path
        return path.resolve()


def _read_object(path: Path, layer: str, *, check_version=True) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except OSError as error:
        raise LayerError(f"{layer} file is unreadable: {path}: {error}") from error
    except ValueError as error:
        raise LayerError(f"{layer} file is not JSON: {path}: {error}") from error
    if not isinstance(value, dict):
        raise LayerError(f"{layer} file must contain an object: {path}")
    if check_version and value.get("schema_version") != 1:
        raise LayerError(f"{layer} file requires schema_version 1: {path}")
    return value


def _reference(document: dict, key: str, owner: Path, layer: str) -> Path:
    value = document.get(key)
    if not isinstance(value, str) or not value:
        raise LayerError(f"{layer} file must declare a non-empty {key}: {owner}")
    # An absolute reference is authoritative after a launcher relocates the
    # snapshot; a relative one is resolved from its declaring file.
    return (owner.parent / value).resolve()


def resolve(path, simulation_path=None) -> Layers:
    """Follow the model link and resolve a separately selected simulation.

    This is intentionally a resolver, not a second loader: it checks structure
    needed to expose the documents and leaves numeric/runtime validation to the
    authoritative C++ loader.  Legacy single-file layouts are refused.
    """
    run_path = Path(path).resolve()
    run = _read_object(run_path, "run")
    if "robot" in run:
        raise LayerError(
            "run uses the retired single-file robot object; "
            "declare robot_instance instead"
        )
    retired = [key for key in ("deployment", "simulation") if key in run]
    if retired:
        raise LayerError(
            "run uses retired layout fields ("
            + ", ".join(sorted(retired))
            + "); pass simulation settings via --simulation"
        )
    instance_path = _reference(run, "robot_instance", run_path, "run")
    instance = _read_object(
        instance_path, "robot instance", check_version=simulation_path is None
    )
    model_path = _reference(instance, "robot_model", instance_path, "robot instance")
    model = _read_object(model_path, "robot model")
    joints = model.get("joints")
    if not isinstance(joints, list) or not joints:
        raise LayerError(
            f"robot model must declare a non-empty joints list: {model_path}"
        )
    for joint in joints:
        if not isinstance(joint, dict) or not isinstance(joint.get("name"), str):
            raise LayerError(f"robot model joint is malformed: {model_path}")
    simulation = {}
    if simulation_path is not None:
        simulation_path = Path(simulation_path).resolve()
        simulation = _read_object(simulation_path, "simulation")
        instance = {"robot_model": instance["robot_model"]}
        backend = "sim"
    else:
        # Older prepared bundles and records linked the profile from the unit.
        backend = run.get("backend", instance.get("backend", "real"))
        embedded = instance.get("simulation")
        if isinstance(embedded, dict):
            raise LayerError(
                "robot instance embeds a simulation object; pass --simulation PATH"
            )
        if embedded is not None:
            simulation_path = _reference(
                instance, "simulation", instance_path, "robot instance"
            )
            simulation = _read_object(simulation_path, "simulation")
        elif backend == "sim":
            raise LayerError(
                f"Sim robot instance must declare a simulation file: {instance_path}"
            )
    return Layers(
        backend=backend,
        run_path=run_path,
        run=run,
        instance_path=instance_path,
        instance=instance,
        model_path=model_path,
        model=model,
        simulation_path=simulation_path,
        simulation=simulation,
    )
