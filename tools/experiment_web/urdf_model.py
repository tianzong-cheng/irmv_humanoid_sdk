"""Parse one operator-supplied URDF into the read-only bench pose model.

The bundle root is the URDF's own directory unless the caller supplies an
explicitly confined root, as the Sim preparation source needs for its
`urdf/robot.urdf` plus sibling `meshes/` layout, and as a `package://` mesh
needs for its package root. Every referenced mesh must resolve inside that
root; the normalised model and the exact canonical asset whitelist are what
the service serves, never an arbitrary path from the browser.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ElementTree
from pathlib import Path
from urllib.parse import quote

_MAX_URDF_BYTES = 4 * 1024 * 1024
_ASSET_URL = "/bench-asset/"
_SIMPLE_TYPES = {
    "fixed",
    "revolute",
    "continuous",
    "prismatic",
}


class UrdfError(ValueError):
    """The URDF or one of its assets cannot be used safely."""


def _number(element: ElementTree.Element | None, name: str, default: float) -> float:
    if element is None:
        return default
    raw = element.get(name)
    if raw is None:
        return default
    try:
        value = float(raw)
    except ValueError as error:
        raise UrdfError(f"{name} is not a number: {raw}") from error
    if not math.isfinite(value):
        raise UrdfError(f"{name} is not finite")
    return value


def _vector(
    element: ElementTree.Element | None, name: str, default: tuple[float, ...]
) -> list[float]:
    if element is None:
        return list(default)
    raw = element.get(name)
    if raw is None:
        return list(default)
    tokens = raw.split()
    if len(tokens) != len(default):
        raise UrdfError(f"{name} must have {len(default)} components")
    result = []
    for token in tokens:
        try:
            value = float(token)
        except ValueError as error:
            raise UrdfError(f"{name} is not a number: {token}") from error
        if not math.isfinite(value):
            raise UrdfError(f"{name} is not finite")
        result.append(value)
    return result


def _origin(element: ElementTree.Element | None) -> dict:
    origin = element.find("origin") if element is not None else None
    return {
        "xyz": _vector(origin, "xyz", (0.0, 0.0, 0.0)),
        "rpy": _vector(origin, "rpy", (0.0, 0.0, 0.0)),
    }


def _geometry(geometry: ElementTree.Element | None) -> dict | None:
    if geometry is None:
        return None
    shape = next(iter(geometry), None)
    if shape is None:
        return None
    if shape.tag == "box":
        return {"type": "box", "size": _vector(shape, "size", (0.0, 0.0, 0.0))}
    if shape.tag == "cylinder":
        return {
            "type": "cylinder",
            "radius": _number(shape, "radius", 0.0),
            "length": _number(shape, "length", 0.0),
        }
    if shape.tag == "sphere":
        return {"type": "sphere", "radius": _number(shape, "radius", 0.0)}
    if shape.tag == "mesh":
        filename = shape.get("filename")
        if not filename:
            raise UrdfError("a mesh has no filename")
        return {
            "type": "mesh",
            "filename": filename,
            "scale": _vector(shape, "scale", (1.0, 1.0, 1.0)),
        }
    raise UrdfError(f"the visual geometry is unsupported: {shape.tag}")


def _visuals(link: ElementTree.Element) -> list[dict]:
    visuals = []
    for visual in link.findall("visual"):
        geometry = _geometry(visual.find("geometry"))
        if geometry is None:
            continue
        visuals.append({"origin": _origin(visual), "geometry": geometry})
    return visuals


def _mesh_path(filename: str, bundle_root: Path, urdf_dir: Path) -> Path:
    """Resolve one mesh reference inside the bundle root.

    A `package://<package>/<path>` reference resolves to
    `<bundle_root>/<path>`, where the caller widens the bundle root to the
    package root for a ROS `urdf/` plus `meshes/` layout. Bare relative paths
    resolve against the URDF's own directory and `file://` names an absolute
    path. Every result must stay inside the bundle root.
    """
    suffix = Path(filename).suffix.lower()
    if suffix not in {".stl", ".obj"}:
        raise UrdfError(f"the mesh format is unsupported: {filename}")
    if filename.startswith("package://"):
        relative = filename[len("package://") :]
        if "/" not in relative:
            raise UrdfError(
                f"the package mesh has no package-relative path: {filename}"
            )
        _package, rest = relative.split("/", 1)
        candidate = (bundle_root / rest).resolve()
    elif filename.startswith("file://"):
        candidate = Path(filename[len("file://") :]).resolve()
    else:
        candidate = (urdf_dir / filename).resolve()
    try:
        candidate.relative_to(bundle_root)
    except ValueError as error:
        raise UrdfError(f"the asset leaves the local bundle: {filename}") from error
    if not candidate.is_file():
        raise UrdfError(f"the asset does not exist: {filename}")
    return candidate


def load_urdf(
    path: Path, asset_root: Path | None = None
) -> tuple[dict, dict[str, Path]]:
    """Return the browser model and the exact asset whitelist.

    `asset_root` must be an existing absolute directory that contains the
    URDF. Without it the URDF's own directory is the bundle root.
    """
    urdf_path = Path(path).resolve()
    if asset_root is None:
        bundle_root = urdf_path.parent
    else:
        bundle_root = Path(asset_root).resolve()
        if not bundle_root.is_dir():
            raise UrdfError("the asset root is not a directory")
        if not urdf_path.is_relative_to(bundle_root):
            raise UrdfError("the URDF leaves the declared asset root")
    if not urdf_path.is_file():
        raise UrdfError(f"the URDF does not exist: {urdf_path}")
    if urdf_path.stat().st_size > _MAX_URDF_BYTES:
        raise UrdfError("the URDF is larger than 4 MiB")
    try:
        text = urdf_path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as error:
        raise UrdfError(f"the URDF cannot be read: {error}") from error
    upper = text.upper()
    if "<!DOCTYPE" in upper or "<!ENTITY" in upper:
        raise UrdfError("the URDF declares a document type or entity")
    try:
        root = ElementTree.fromstring(text)
    except ElementTree.ParseError as error:
        raise UrdfError(f"the URDF is not well-formed XML: {error}") from error
    if root.tag != "robot":
        raise UrdfError("the document root is not a robot")
    robot_name = root.get("name", "")

    links = []
    link_names = set()
    for link in root.findall("link"):
        name = link.get("name")
        if not name:
            raise UrdfError("a link has no name")
        if name in link_names:
            raise UrdfError(f"the link name is repeated: {name}")
        link_names.add(name)
        links.append({"name": name, "visuals": _visuals(link)})
    if not links:
        raise UrdfError("the robot has no links")

    joints = []
    joint_names = set()
    children = set()
    parents = {link["name"]: None for link in links}
    for joint in root.findall("joint"):
        name = joint.get("name")
        if not name:
            raise UrdfError("a joint has no name")
        if name in joint_names:
            raise UrdfError(f"the joint name is repeated: {name}")
        joint_names.add(name)
        kind = joint.get("type")
        if kind not in _SIMPLE_TYPES:
            raise UrdfError(f"the joint type is unsupported: {name} ({kind})")
        parent = joint.find("parent")
        child = joint.find("child")
        parent_name = parent.get("link") if parent is not None else None
        child_name = child.get("link") if child is not None else None
        if not parent_name or not child_name:
            raise UrdfError(f"the joint has no parent or child: {name}")
        if parent_name not in link_names or child_name not in link_names:
            raise UrdfError(f"the joint names a link that does not exist: {name}")
        if child_name in children:
            raise UrdfError(f"the link has more than one parent joint: {child_name}")
        children.add(child_name)
        parents[child_name] = parent_name
        limit = joint.find("limit")
        entry = {
            "name": name,
            "type": kind,
            "parent": parent_name,
            "child": child_name,
            "origin": _origin(joint),
            "axis": _vector(joint.find("axis"), "xyz", (1.0, 0.0, 0.0)),
            "limit": None
            if limit is None
            else {
                "lower": _number(limit, "lower", 0.0),
                "upper": _number(limit, "upper", 0.0),
            },
        }
        if entry["type"] in {"revolute", "continuous", "prismatic"}:
            if not any(entry["axis"]):
                raise UrdfError(f"the joint axis is zero: {name}")
        joints.append(entry)

    roots = sorted(name for name, parent in parents.items() if parent is None)
    if len(roots) != 1:
        raise UrdfError("the robot must have exactly one root link")
    # Every link must be reachable from the single root; a detached cycle would
    # otherwise leave transforms undefined.
    reached = set()
    pending = [roots[0]]
    by_parent: dict[str, list[str]] = {}
    for joint in joints:
        by_parent.setdefault(joint["parent"], []).append(joint["child"])
    while pending:
        name = pending.pop()
        if name in reached:
            raise UrdfError(f"the robot link graph has a cycle at: {name}")
        reached.add(name)
        pending.extend(by_parent.get(name, []))
    if reached != link_names:
        raise UrdfError("the robot link graph is disconnected")

    assets: dict[str, Path] = {}
    for link in links:
        for visual in link["visuals"]:
            geometry = visual["geometry"]
            if geometry["type"] != "mesh":
                continue
            filename = geometry["filename"]
            resolved = _mesh_path(filename, bundle_root, urdf_path.parent)
            try:
                relative = resolved.relative_to(bundle_root).as_posix()
            except ValueError as error:  # Defensive: _mesh_path already checks.
                raise UrdfError(
                    f"the asset leaves the local bundle: {filename}"
                ) from error
            geometry["path"] = relative
            geometry["url"] = _ASSET_URL + quote(relative)
            assets[relative] = resolved

    model = {
        "robot_name": robot_name,
        "root_link": roots[0],
        "links": links,
        "joints": joints,
        "assets": [
            {"path": path, "url": _ASSET_URL + quote(path)} for path in sorted(assets)
        ],
    }
    return model, assets


__all__ = ["UrdfError", "load_urdf"]
