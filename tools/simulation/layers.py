"""Read the three declarative robot layers for standalone Python consumers.

The C++ SDK loader owns validation, limit intersection and configuration
identity.  This module only follows the same explicit references for offline
tools that need raw model or instance data (for example evidence evaluation).
It never merges layers and never accepts the retired single-file layout.
"""

import json
from dataclasses import dataclass
from pathlib import Path


class LayerError(ValueError):
    """A configuration layer is missing, malformed or still single-file."""


@dataclass(frozen=True)
class Layers:
    """The three documents and the paths that declared them."""

    deployment_path: Path
    deployment: dict
    instance_path: Path
    instance: dict
    model_path: Path
    model: dict

    @property
    def simulation(self) -> dict:
        """The simulation asset section owned by the robot instance."""
        value = self.instance.get("simulation")
        return value if isinstance(value, dict) else {}

    def joint_names(self) -> tuple[str, ...]:
        """Model joint order; the SDK filters active slots in this order."""
        return tuple(joint["name"] for joint in self.model["joints"])

    def joint_position_bounds(self) -> list[dict]:
        """Effective position bounds for a C++-validated Sim deployment."""
        overrides = self.deployment.get("joint_position_limits", {})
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


def _read_object(path: Path, layer: str) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except OSError as error:
        raise LayerError(f"{layer} file is unreadable: {path}: {error}") from error
    except ValueError as error:
        raise LayerError(f"{layer} file is not JSON: {path}: {error}") from error
    if not isinstance(value, dict):
        raise LayerError(f"{layer} file must contain an object: {path}")
    if value.get("schema_version") != 1:
        raise LayerError(f"{layer} file requires schema_version 1: {path}")
    return value


def _reference(document: dict, key: str, owner: Path, layer: str) -> Path:
    value = document.get(key)
    if not isinstance(value, str) or not value:
        raise LayerError(f"{layer} file must declare a non-empty {key}: {owner}")
    # An absolute reference is authoritative after a launcher relocates the
    # deployment snapshot; a relative one is resolved from its declaring file.
    return (owner.parent / value).resolve()


def resolve(path) -> Layers:
    """Resolve deployment -> robot instance -> robot model by explicit reference.

    This is intentionally a resolver, not a second loader: it checks structure
    needed to expose the documents and leaves numeric/runtime validation to the
    authoritative C++ loader.  Legacy single-file deployments are refused.
    """
    deployment_path = Path(path).resolve()
    deployment = _read_object(deployment_path, "deployment")
    if "robot" in deployment:
        raise LayerError(
            "deployment uses the retired single-file robot object; "
            "declare robot_instance instead"
        )
    instance_path = _reference(
        deployment, "robot_instance", deployment_path, "deployment"
    )
    instance = _read_object(instance_path, "robot instance")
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
    return Layers(
        deployment_path=deployment_path,
        deployment=deployment,
        instance_path=instance_path,
        instance=instance,
        model_path=model_path,
        model=model,
    )


resolve_deployment = resolve
