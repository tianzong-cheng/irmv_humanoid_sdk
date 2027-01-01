"""Versioned install layout, manifests and operator-file migration."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Sequence

from .runner import Runner

MANIFEST_SCHEMA = "irmv-install-manifest/1"
MANIFEST_NAME = "installed.json"
USB_ID_RE = re.compile(r"^([0-9a-fA-F]{4}):([0-9a-fA-F]{4})$")
LSUSB_ID_RE = re.compile(r"\bID ([0-9a-fA-F]{4}:[0-9a-fA-F]{4})\b")


class LayoutError(RuntimeError):
    pass


def parse_usb_id(text: str) -> tuple[str, str]:
    match = USB_ID_RE.fullmatch(text.strip())
    if match is None:
        raise LayoutError(
            f"USB id {text!r} is not four hex digits, ':', four hex digits"
        )
    return match.group(1).lower(), match.group(2).lower()


def detect_usb_ids(
    lsusb_text: str,
    can_candidates: Sequence[str],
    imu_candidates: Sequence[str],
) -> tuple[str, str]:
    present = {match.lower() for match in LSUSB_ID_RE.findall(lsusb_text)}

    def choose(label: str, candidates: Sequence[str]) -> str:
        matches = [
            candidate for candidate in candidates if candidate.lower() in present
        ]
        if len(matches) == 1:
            return matches[0].lower()
        if not matches:
            raise LayoutError(
                f"no {label} device matched {', '.join(candidates)}; "
                "pass its USB vendor:product explicitly"
            )
        raise LayoutError(
            f"more than one {label} candidate is attached "
            f"({', '.join(matches)}); pass one explicitly"
        )

    return choose("CAN-FD", can_candidates), choose("IMU", imu_candidates)


def build_id(revision: str, now: datetime | None = None) -> str:
    stamp = (now or datetime.now(timezone.utc)).strftime("%Y%m%dT%H%M%SZ")
    short = re.sub(r"[^A-Za-z0-9_.-]+", "-", revision.strip())[:12].strip("-")
    if not short:
        short = "unknown"
    return f"{short}-{stamp}"


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def relative_files(root: Path) -> list[str]:
    if not root.is_dir():
        return []
    files: list[str] = []
    for path in sorted(root.rglob("*")):
        if path.is_file() or path.is_symlink():
            files.append(str(path.relative_to(root)))
    return files


def operator_files(old_root: Path, new_root: Path) -> list[str]:
    """Old files that the new package tree does not own.

    A path that exists in the new tree is package-owned and wins. This copy
    policy keeps measured configuration and operator assets while preventing an
    old schema, Fake deployment or removed binary from surviving an update.
    """
    owned: set[str] = set()
    if (old_root / MANIFEST_NAME).is_file():
        try:
            owned = set(read_manifest(old_root).get("files", []))
        except LayoutError:
            owned = set()
    selected: list[str] = []
    for relative in relative_files(old_root):
        if relative == MANIFEST_NAME or relative in owned:
            continue
        if not relative.startswith(("etc/irmv/", "share/irmv/")):
            continue
        if (
            not (new_root / relative).exists()
            and not (new_root / relative).is_symlink()
        ):
            selected.append(relative)
    return selected


def copy_operator_files(old_root: Path, new_root: Path) -> list[str]:
    copied: list[str] = []
    for relative in operator_files(old_root, new_root):
        source = old_root / relative
        target = new_root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        if source.is_symlink():
            if target.exists() or target.is_symlink():
                target.unlink()
            target.symlink_to(source.readlink())
        else:
            shutil.copy2(source, target)
        copied.append(relative)
    return copied


def write_manifest(version_dir: Path, document: dict) -> None:
    document = dict(document)
    document.setdefault("schema", MANIFEST_SCHEMA)
    target = version_dir / MANIFEST_NAME
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + ".tmp")
    temporary.write_text(
        json.dumps(document, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    temporary.replace(target)


def read_manifest(version_dir: Path) -> dict:
    path = version_dir / MANIFEST_NAME
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise LayoutError(f"cannot read {path}: {error}") from error
    if not isinstance(document, dict):
        raise LayoutError(f"{path} does not contain a manifest object")
    return document


def version_dirs(versions_dir: Path) -> list[Path]:
    if not versions_dir.is_dir():
        return []
    versions = [
        path
        for path in versions_dir.iterdir()
        if path.is_dir() and not path.is_symlink() and (path / MANIFEST_NAME).is_file()
    ]
    return sorted(
        versions, key=lambda path: read_manifest(path).get("created", ""), reverse=True
    )


def current_target(prefix: Path) -> Path | None:
    if not prefix.is_symlink():
        return None
    return prefix.resolve()


def atomic_switch(runner: Runner, prefix: Path, target: Path, sudo: bool) -> None:
    if not runner.dry_run and not target.is_dir():
        raise LayoutError(f"version directory does not exist: {target}")
    temporary = prefix.with_name(prefix.name + ".new")
    if not runner.dry_run and (temporary.exists() or temporary.is_symlink()):
        runner.run(["rm", "-f", str(temporary)], sudo=sudo)
    runner.run(["ln", "-s", str(target), str(temporary)], sudo=sudo)
    runner.run(["mv", "-Tf", str(temporary), str(prefix)], sudo=sudo)


def remove_tree(runner: Runner, path: Path, sudo: bool) -> None:
    runner.run(["rm", "-rf", "--", str(path)], sudo=sudo)


def prune_versions(
    runner: Runner,
    versions_dir: Path,
    keep: int,
    current: Path,
    sudo: bool,
) -> list[Path]:
    if keep < 1:
        raise LayoutError("--keep must be at least 1")
    removed: list[Path] = []
    for index, version in enumerate(version_dirs(versions_dir)):
        if index < keep or version == current:
            continue
        remove_tree(runner, version, sudo=sudo)
        removed.append(version)
    return removed


def adopt_legacy_prefix(
    runner: Runner, prefix: Path, versions_dir: Path, sudo: bool
) -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    target = versions_dir / f"legacy-{stamp}"
    runner.run(["mkdir", "-p", str(versions_dir)], sudo=sudo)
    runner.run(["mv", str(prefix), str(target)], sudo=sudo)
    return target


def config_hashes(config_root: Path) -> dict[str, str]:
    names = ("run.json", "instance.json", "model.json", "simulation.json")
    hashes: dict[str, str] = {}
    for name in names:
        path = config_root / name
        if path.is_file():
            hashes[name] = file_sha256(path)
    return hashes


def _read_config(path: Path) -> dict:
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise LayoutError(f"cannot read {path}: {error}") from error
    if not isinstance(document, dict):
        raise LayoutError(f"{path}: expected a JSON object")
    return document


def _policy_reference(run: dict, run_path: Path) -> tuple[dict, Path] | None:
    application = run.get("application", {})
    policy = application.get("policy", {}) if isinstance(application, dict) else None
    if not isinstance(policy, dict):
        raise LayoutError(f"{run_path}: expected an application.policy object")
    reference = policy.get("model_path")
    if reference is None:
        return None
    if not isinstance(reference, str) or not reference:
        raise LayoutError(f"{run_path}: application.policy.model_path must name a file")
    path = run_path.parent / reference
    if not path.is_file():
        raise LayoutError(
            f"{run_path}: application.policy.model_path points to a missing file: "
            f"{path.resolve()}; provision the ONNX model before installing"
        )
    return policy, path


def check_config_dir(config_dir: Path) -> None:
    run_path = config_dir / "run.json"
    _policy_reference(_read_config(run_path), run_path)


def copy_config_dir(config_dir: Path, version_dir: Path, source: Path) -> list[str]:
    config_root = version_dir / "etc/irmv"
    run_path = config_dir / "run.json"
    run = _read_config(run_path)
    policy_ref = _policy_reference(run, run_path)
    rewrites: dict[str, dict] = {}
    copied: list[str] = []
    if policy_ref is not None:
        policy, path = policy_ref
        target = version_dir / "share/irmv/policy" / path.name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)
        target.chmod(0o644)  # The Real service runs as a different user.
        policy["model_path"] = os.path.relpath(target, config_root)
        rewrites["run.json"] = run
        copied.append(str(target.relative_to(version_dir)))

    model_path = config_dir / "model.json"
    if model_path.is_file():
        model = _read_config(model_path)
        urdf_ref = model.get("urdf_path")
        bundled = source / "deps/irmv-humanoid-v3-description"
        for relative in (
            "urdf/irmv_v3.urdf",
            "irmv_v3.urdf",
            "irmv_v3_fixed_neck.urdf",
        ):
            if (
                not isinstance(urdf_ref, str)
                or (model_path.parent / urdf_ref).resolve()
                != (bundled / relative).resolve()
            ):
                continue
            target = version_dir / "share/irmv/robot_description" / relative
            # The lower-body example also ships with the older ROS layout.
            if relative == "urdf/irmv_v3.urdf" and not target.is_file():
                target = target.parent.parent / target.name
            if not target.is_file():
                raise LayoutError(
                    f"{model_path}: CMake did not install the robot description at "
                    f"{target}; initialize the robot-description submodule and rebuild"
                )
            model["urdf_path"] = os.path.relpath(target, config_root)
            rewrites["model.json"] = model
            break

    names = ("run.json", "instance.json", "model.json", "simulation.json")
    for name in names:
        path = config_dir / name
        if not path.is_file():
            continue
        target = config_root / name
        target.parent.mkdir(parents=True, exist_ok=True)
        if name in rewrites:
            target.write_text(
                json.dumps(rewrites[name], indent=2) + "\n", encoding="utf-8"
            )
        else:
            shutil.copy2(path, target)
        copied.append(str(target.relative_to(version_dir)))
    return copied


def iter_versions(versions: Iterable[Path]) -> Iterable[tuple[Path, dict]]:
    for path in versions:
        yield path, read_manifest(path)
