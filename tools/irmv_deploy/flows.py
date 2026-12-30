"""Real and Sim installation flows."""

from __future__ import annotations

import argparse
import os
import shutil
import sys
import tempfile
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

from . import host, layout
from .layout import LayoutError
from .runner import Runner


def _log(message: str) -> None:
    print(f"==> {message}", flush=True)


def _source(args: argparse.Namespace) -> Path:
    return Path(args.source).expanduser().resolve()


def _prefix(args: argparse.Namespace) -> Path:
    return Path(args.prefix).expanduser().absolute()


def _link_path(args: argparse.Namespace) -> Path | None:
    if getattr(args, "no_link", False):
        return None
    value = getattr(args, "link", None)
    if value:
        return Path(value).expanduser().absolute()
    return Path.home() / ".local" / "bin" / "irmv"


def _check_link_path(link: Path | None) -> None:
    if link is None or link.is_symlink():
        return
    if link.exists():
        raise LayoutError(
            f"{link} exists and is not a symlink; pass --link PATH or --no-link"
        )


def _link_launcher(runner: Runner, args: argparse.Namespace, prefix: Path) -> None:
    link = _link_path(args)
    if link is None:
        return
    target = prefix / "bin" / "irmv"
    if not target.is_file():
        raise LayoutError(f"installed launcher is missing: {target}")
    _check_link_path(link)
    if not link.parent.exists():
        runner.run(["mkdir", "-p", str(link.parent)], sudo=False)
    runner.run(["ln", "-sfn", str(target), str(link)], sudo=False)
    if not link.is_symlink() or link.resolve() != target.resolve():
        raise LayoutError(f"cannot create launcher symlink: {link} -> {target}")
    print(f"linked: {link} -> {target}")
    directory = os.path.abspath(link.parent)
    entries = {
        os.path.abspath(os.path.expanduser(entry))
        for entry in os.environ.get("PATH", "").split(os.pathsep)
        if entry
    }
    if directory not in entries:
        print(f"note: add {directory} to PATH to run `{link.name}`")


def _versions_dir(args: argparse.Namespace, prefix: Path) -> Path:
    if getattr(args, "versions_dir", None):
        return Path(args.versions_dir).expanduser().absolute()
    return prefix.with_name(prefix.name + "-versions")


def _cmake_version(runner: Runner) -> tuple[int, int]:
    output = runner.capture(["cmake", "--version"])
    first = output.splitlines()[0] if output.splitlines() else ""
    parts = first.split()
    for part in parts:
        if part[0].isdigit():
            numbers = part.split(".")
            if len(numbers) >= 2 and numbers[0].isdigit() and numbers[1].isdigit():
                return int(numbers[0]), int(numbers[1])
    raise LayoutError(f"cannot parse cmake version from {first!r}")


def _require_tool(name: str, hint: str) -> None:
    if shutil.which(name) is None:
        raise LayoutError(f"{name} is required; {hint}")


def _require_cmake(runner: Runner, required: tuple[int, int]) -> None:
    _require_tool("cmake", "install it before running this installer")
    version = _cmake_version(runner)
    if version < required:
        raise LayoutError(
            f"CMake {required[0]}.{required[1]} or newer is required, found "
            f"{version[0]}.{version[1]}"
        )


def _require_clean_source(runner: Runner, source: Path) -> None:
    result = runner.run(
        ["git", "-C", str(source), "status", "--porcelain", "--untracked-files=no"],
        capture=True,
    )
    if result.stdout.strip():
        raise LayoutError(
            "the source tree has tracked modifications; the robot preset "
            "requires a clean source checkout"
        )


def _revision(runner: Runner, source: Path) -> tuple[str, bool]:
    revision = runner.capture(["git", "-C", str(source), "rev-parse", "HEAD"]).strip()
    status = runner.capture(
        ["git", "-C", str(source), "status", "--porcelain", "--untracked-files=no"]
    )
    return revision, bool(status.strip())


DESCRIPTION_SUBMODULE = "deps/irmv-humanoid-v3-description"


def _submodule_urls(source: Path) -> list[str]:
    path = source / ".gitmodules"
    if not path.is_file():
        return []
    urls: list[str] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("url ="):
            urls.append(stripped.split("=", 1)[1].strip())
    return urls


def _submodule_url(source: Path, module_path: str) -> str | None:
    path = source / ".gitmodules"
    if not path.is_file():
        return None
    current: dict[str, str] = {}
    entries: list[dict[str, str]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("[submodule"):
            if current:
                entries.append(current)
            current = {}
        elif stripped.startswith("path =") and current is not None:
            current["path"] = stripped.split("=", 1)[1].strip()
        elif stripped.startswith("url =") and current is not None:
            current["url"] = stripped.split("=", 1)[1].strip()
    if current:
        entries.append(current)
    for entry in entries:
        if entry.get("path") == module_path:
            return entry.get("url")
    return None


def _preflight_common(args: argparse.Namespace, runner: Runner, source: Path) -> None:
    if not source.is_dir():
        raise LayoutError(f"source directory does not exist: {source}")
    if not (source / ".git").exists():
        raise LayoutError(f"source directory is not a git checkout: {source}")
    _require_tool("git", "install git before running this installer")
    _require_tool("python3", "install Python 3 before running this installer")
    required = (3, 26) if args.mode == "real" else (3, 22)
    _require_cmake(runner, required)
    if args.mode == "real":
        if shutil.which("c++") is None and shutil.which("g++") is None:
            raise LayoutError("a C++17 compiler is required")
        if not getattr(args, "allow_dirty", False):
            _require_clean_source(runner, source)
    if getattr(args, "config_dir", None):
        config_dir = Path(args.config_dir).expanduser().resolve()
        layout.check_config_dir(config_dir)
    if not _prefix(args).is_absolute():
        raise LayoutError("the install prefix must be absolute")
    _check_link_path(_link_path(args))


def _check_submodule_access(runner: Runner, source: Path) -> None:
    for url in _submodule_urls(source):
        _log(f"checking Codeup access: {url}")
        result = runner.run(
            ["git", "-C", str(source), "ls-remote", "--", url],
            check=False,
            capture=True,
            timeout=30,
        )
        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip()
            raise LayoutError(
                f"cannot access {url} with the current SSH credentials. "
                "Load the Codeup key or use an existing checkout of the pinned "
                f"submodule commits. {detail}"
            )


def _update_submodules(runner: Runner, source: Path, skip: bool) -> None:
    if skip:
        _log("skipping submodule update; verifying the existing checkout")
    else:
        _check_submodule_access(runner, source)
        _log("updating pinned submodules")
        runner.run(
            ["git", "-C", str(source), "submodule", "update", "--init", "--recursive"],
            capture=False,
        )
    _log("verifying hardware dependency pins")
    runner.run(
        [
            sys.executable,
            str(source / "tools/verify_hardware_dependencies.py"),
            str(source),
        ],
        cwd=source,
    )


def _verify_description_submodule(runner: Runner, source: Path, required: bool) -> None:
    checkout = source / DESCRIPTION_SUBMODULE
    listing = runner.capture(
        ["git", "-C", str(source), "ls-tree", "HEAD", DESCRIPTION_SUBMODULE]
    ).strip()
    if not listing:
        if required:
            raise LayoutError(
                f"{DESCRIPTION_SUBMODULE} is not recorded as a gitlink in {source}"
            )
        return
    expected = listing.split()[2]
    if not (checkout / ".git").exists():
        if required:
            raise LayoutError(
                f"submodule update did not initialize {DESCRIPTION_SUBMODULE}"
            )
        _log(f"robot-description submodule is not initialized at {checkout}")
        return
    actual = runner.capture(["git", "-C", str(checkout), "rev-parse", "HEAD"]).strip()
    if actual != expected:
        raise LayoutError(
            f"{DESCRIPTION_SUBMODULE} checkout {actual} does not match pinned "
            f"{expected}; run git submodule update --init --recursive"
        )


def _update_sim_submodules(runner: Runner, source: Path, skip: bool) -> None:
    if skip:
        _log("skipping submodule update; verifying the existing checkout")
    else:
        url = _submodule_url(source, DESCRIPTION_SUBMODULE)
        if url is None:
            raise LayoutError(
                f"{DESCRIPTION_SUBMODULE} has no URL in {source / '.gitmodules'}"
            )
        _log(f"checking robot-description access: {url}")
        result = runner.run(
            ["git", "-C", str(source), "ls-remote", "--", url],
            check=False,
            capture=True,
            timeout=30,
        )
        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip()
            raise LayoutError(
                f"cannot access {url}; load the SSH key or use --skip-submodules "
                f"with an existing checkout. {detail}"
            )
        _log("updating the pinned robot-description submodule")
        runner.run(
            [
                "git",
                "-C",
                str(source),
                "submodule",
                "update",
                "--init",
                "--recursive",
                "--",
                DESCRIPTION_SUBMODULE,
            ],
            capture=False,
        )
    _verify_description_submodule(runner, source, required=not skip)


def _preset(mode: str) -> str:
    return "robot" if mode == "real" else mode


def _configure_arguments(preset: str, build_dir: Path, fresh: bool) -> list[str]:
    command = ["cmake", "--preset", preset]
    if fresh:
        command.append("--fresh")
    command.extend(["-B", str(build_dir)])
    return command


def _clear_configure_cache(build_dir: Path) -> None:
    cache = build_dir / "CMakeCache.txt"
    if cache.is_file() or cache.is_symlink():
        cache.unlink()
    files = build_dir / "CMakeFiles"
    if files.is_dir():
        shutil.rmtree(files)


CACHE_PATH_KEYS = (
    "CMAKE_CXX_COMPILER",
    "CMAKE_C_COMPILER",
    "CMAKE_TOOLCHAIN_FILE",
    "CMAKE_AR",
    "CMAKE_RANLIB",
    "CMAKE_CXX_COMPILER_AR",
    "CMAKE_CXX_COMPILER_RANLIB",
    "CMAKE_C_COMPILER_AR",
    "CMAKE_C_COMPILER_RANLIB",
    "CMAKE_MAKE_PROGRAM",
)


def _cache_paths(build_dir: Path) -> dict[str, str]:
    cache = build_dir / "CMakeCache.txt"
    if not cache.is_file():
        return {}
    values: dict[str, str] = {}
    try:
        lines = cache.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return {}
    for line in lines:
        for key in CACHE_PATH_KEYS:
            if line.startswith(key + ":") and "=" in line:
                values[key] = line.split("=", 1)[1].strip()
    return values


def _stale_cache_arguments(
    build_dir: Path, cxx: str | None, cc: str | None
) -> list[str]:
    """Repair a cache whose configured compiler or toolchain was removed.

    A previous attempt may have used a temporary toolchain. Reconfiguring from
    that cache fails before the project can start. Passing the current
    compilers only when the cached ones are missing preserves a valid cache and
    its offline dependency prefixes.
    """
    values = _cache_paths(build_dir)
    if not values:
        return []
    missing = [
        key
        for key in CACHE_PATH_KEYS
        if values.get(key)
        and values[key].startswith("/")
        and not Path(values[key]).exists()
    ]
    if not missing:
        return []
    arguments: list[str] = []
    if "CMAKE_CXX_COMPILER" in missing or "CMAKE_C_COMPILER" in missing:
        if cxx is None or cc is None:
            raise LayoutError(
                "the build tree names a missing compiler; install a C++17 "
                "compiler or remove the build cache"
            )
        arguments.extend(
            [
                f"-DCMAKE_CXX_COMPILER={cxx}",
                f"-DCMAKE_C_COMPILER={cc}",
            ]
        )
    for key in missing:
        if key in ("CMAKE_CXX_COMPILER", "CMAKE_C_COMPILER"):
            continue
        arguments.extend(["-U", key])
    return arguments


def _build(
    runner: Runner,
    args: argparse.Namespace,
    source: Path,
    *,
    build_dir: Path,
    simulation_python: Path | None = None,
    identity: host.Identity | None = None,
) -> None:
    preset = _preset(args.mode)
    fresh = getattr(args, "fresh", False)
    if fresh and _cmake_version(runner) < (3, 24):
        # --fresh was added in CMake 3.24. A Sim install may run on 3.22, so
        # remove the cache directly; dependency source/build trees stay.
        _clear_configure_cache(build_dir)
        fresh = False
    command = _configure_arguments(preset, build_dir, fresh)
    if not fresh:
        command.extend(
            _stale_cache_arguments(
                build_dir,
                shutil.which("c++") or shutil.which("g++"),
                shutil.which("cc") or shutil.which("gcc"),
            )
        )
    if args.mode == "real":
        assert identity is not None
        command.extend(
            [
                f"-DIRMV_SERVICE_USER={identity.service_user}",
                f"-DIRMV_SERVICE_GROUP={identity.service_group}",
                f"-DIRMV_DEVICE_GROUP={identity.device_group}",
                f"-DIRMV_CAN_USB_ID={identity.can_usb_id}",
                f"-DIRMV_IMU_USB_ID={identity.imu_usb_id}",
            ]
        )
        if getattr(args, "allow_dirty", False):
            command.append("-DIRMV_REQUIRE_CLEAN_BUILD=OFF")
    else:
        assert simulation_python is not None
        command.append(f"-DIRMV_SIMULATION_PYTHON={simulation_python}")
    _log(f"configuring the {args.mode} preset")
    runner.run(command, cwd=source, capture=False)
    _log("building")
    runner.run(
        ["cmake", "--build", str(build_dir), "-j", str(args.jobs)],
        cwd=source,
        capture=False,
    )
    if not args.skip_tests:
        _log("running the core test label")
        runner.run(
            [
                "ctest",
                "--test-dir",
                str(build_dir),
                "-L",
                "core",
                "--output-on-failure",
            ],
            cwd=source,
            capture=False,
        )


def _stage(
    runner: Runner,
    args: argparse.Namespace,
    source: Path,
    build_dir: Path,
    prefix: Path,
) -> tuple[Path, Path]:
    staging = Path(tempfile.mkdtemp(prefix="irmv-install-"))
    try:
        _log(f"staging the install tree for {prefix}")
        runner.run(
            ["cmake", "--install", str(build_dir), "--prefix", str(prefix)],
            cwd=source,
            env={"DESTDIR": str(staging)},
            capture=False,
        )
        staged = staging / str(prefix).lstrip("/")
        if not staged.is_dir():
            raise LayoutError(f"cmake --install produced no tree below {staging}")
        return staging, staged
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise


def _assemble(
    runner: Runner,
    args: argparse.Namespace,
    staged: Path,
    version_dir: Path,
    *,
    sudo: bool,
) -> list[str]:
    if version_dir.exists() or version_dir.is_symlink():
        if not args.force:
            raise LayoutError(
                f"{version_dir} already exists; pass --force to replace it"
            )
        layout.remove_tree(runner, version_dir, sudo=sudo)
    _log(f"assembling {version_dir}")
    if sudo:
        runner.run(["mkdir", "-p", str(version_dir.parent)], sudo=True)
        runner.run(["mkdir", "-p", str(version_dir)], sudo=True)
        runner.run(["cp", "-a", f"{staged}/.", f"{version_dir}/"], sudo=True)
        # Configuration migration and the manifest are written by the invoking
        # user. Hand the new tree over temporarily; the flow restores root
        # ownership before the symlink switch.
        runner.run(
            ["chown", "-R", f"{os.getuid()}:{os.getgid()}", str(version_dir)],
            sudo=True,
        )
    else:
        version_dir.parent.mkdir(parents=True, exist_ok=True)
        shutil.copytree(staged, version_dir)
    return layout.relative_files(version_dir)


def _migrate_config(
    args: argparse.Namespace,
    source: Path,
    version_dir: Path,
    old_root: Path | None,
) -> list[str]:
    config_root = version_dir / "etc/irmv"
    copied: list[str] = []
    # Materialize explicit configuration first so it wins over migrated files.
    if getattr(args, "config_dir", None):
        copied.extend(
            layout.copy_config_dir(
                Path(args.config_dir).expanduser().resolve(), version_dir, source
            )
        )
    if old_root is not None and old_root.is_dir():
        copied.extend(layout.copy_operator_files(old_root, version_dir))
    if not (config_root / "run.json").is_file():
        raise LayoutError(
            "the new version has no etc/irmv/run.json. Pass --config-dir with "
            "the deployment files, or install over an existing configuration."
        )
    return sorted(copied)


def _manifest(
    args: argparse.Namespace,
    source: Path,
    version_dir: Path,
    runner: Runner,
    *,
    identity: host.Identity | None,
    copied: list[str],
    package_files: list[str],
) -> dict:
    revision, dirty = _revision(runner, source)
    document = {
        "schema": layout.MANIFEST_SCHEMA,
        "mode": args.mode,
        "build_id": version_dir.name,
        "prefix": str(_prefix(args)),
        "versions_dir": str(version_dir.parent),
        "created": datetime.now(timezone.utc).isoformat(),
        "revision": revision,
        "dirty": dirty,
        "config_hashes": layout.config_hashes(version_dir / "etc/irmv"),
        "migrated_files": copied,
        "files": package_files,
    }
    if identity is not None:
        document["identity"] = asdict(identity)
    layout.write_manifest(version_dir, document)
    return document


def _verify(
    runner: Runner,
    prefix: Path,
    source: Path,
    *,
    mode: str,
    identity: host.Identity | None,
) -> None:
    launcher = prefix / "bin/irmv-sdk"
    if not launcher.is_file():
        raise LayoutError(f"installed launcher is missing: {launcher}")
    for name in ("robot_runtime", "application", "irmv_maintenance", "read_record"):
        binary = prefix / "bin" / name
        if not binary.is_file():
            continue
        result = runner.run(["ldd", str(binary)], check=False, capture=True)
        if result.returncode != 0:
            raise LayoutError(f"ldd failed for {binary}: {result.stderr.strip()}")
        if str(source) in result.stdout or str(source) in result.stderr:
            raise LayoutError(f"{binary} resolves a build or source path")
    if mode == "real":
        unit = Path("/etc/systemd/system/irmv-sdk.service")
        if unit.is_file():
            runner.run(["systemd-analyze", "verify", str(unit)], capture=True)
        assert identity is not None
        runner.run(
            [str(prefix / "bin/irmv_maintenance"), "--help"],
            user=identity.service_user,
            capture=True,
        )
        runner.run([str(launcher), "--help"], user=identity.service_user, capture=True)
    else:
        runner.run([str(launcher), "--help"], capture=True)
        sim_entry = prefix / "bin/irmv"
        if sim_entry.is_file():
            runner.run([str(sim_entry), "--help"], capture=True)


def _rollback(
    runner: Runner,
    prefix: Path,
    versions_dir: Path,
    source: Path,
    *,
    mode: str,
    identity: host.Identity | None,
) -> int:
    current = layout.current_target(prefix)
    versions = layout.version_dirs(versions_dir)
    candidates = [path for path in versions if path != current]
    if not candidates:
        raise LayoutError("no previous version to roll back to")
    target = candidates[0]
    if mode == "real":
        active = host.active_units(runner)
        if active:
            raise LayoutError(
                "refusing to roll back while an SDK unit is active: "
                + ", ".join(active)
            )
    _log(f"rolling back {prefix} to {target}")
    layout.atomic_switch(runner, prefix, target, sudo=(mode == "real"))
    _verify(runner, prefix, source, mode=mode, identity=identity)
    print(f"rolled back to {target.name}")
    return 0


def _print_plan(args: argparse.Namespace, prefix: Path, versions_dir: Path) -> None:
    print(f"mode: {args.mode}")
    print(f"source: {_source(args)}")
    print(f"prefix: {prefix}")
    print(f"versions: {versions_dir}")
    if getattr(args, "config_dir", None):
        print(f"config: {Path(args.config_dir).expanduser().resolve()}")
    link = _link_path(args)
    if link is not None:
        print(f"link: {link} -> {prefix}/bin/irmv")
    if args.mode == "real":
        print("host changes: service account, udev, tmpfiles, unit, DDS namespace")
        print("Real motion is never armed by this installer")


def _run_venv(runner: Runner, args: argparse.Namespace, source: Path) -> Path:
    if getattr(args, "sim_python", None):
        # Resolving a venv's python symlink would select the system packages.
        interpreter = Path(args.sim_python).expanduser().absolute()
        if not interpreter.is_file():
            raise LayoutError(f"simulation interpreter does not exist: {interpreter}")
        return interpreter
    venv = (
        Path(args.venv).expanduser().absolute()
        if getattr(args, "venv", None)
        else Path.home() / ".local/share/irmv-sim/venv"
    )
    python = venv / "bin/python"
    if not python.is_file():
        if args.skip_sim_deps:
            raise LayoutError(f"{venv} does not exist and --skip-sim-deps was given")
        _log(f"creating simulation environment {venv}")
        runner.run([sys.executable, "-m", "venv", str(venv)], capture=False)
    if not args.skip_sim_deps:
        _log("installing pinned simulation packages")
        runner.run(
            [
                str(python),
                "-m",
                "pip",
                "install",
                "--disable-pip-version-check",
                "-r",
                str(source / "tools/simulation/requirements.txt"),
            ],
            capture=False,
        )
    return python


def _real_identity(
    args: argparse.Namespace, check_runner: Runner, prefix: Path
) -> host.Identity:
    detected, existing = host.detect_identity(prefix)
    identity = host.resolve_identity(
        detected,
        service_user=args.service_user,
        service_group=args.service_group,
        device_group=args.device_group,
        can_usb_id=args.can_usb_id,
        imu_usb_id=args.imu_usb_id,
    )
    if existing and not any(
        (
            args.service_user,
            args.service_group,
            args.device_group,
            args.can_usb_id,
            args.imu_usb_id,
        )
    ):
        _log("reusing the identity of the existing installation")
    return host.detect_attached_usb(identity, check_runner)


def run_real(args: argparse.Namespace) -> int:
    source = _source(args)
    prefix = _prefix(args)
    versions_dir = _versions_dir(args, prefix)
    check_runner = Runner(verbose=args.verbose)
    _preflight_common(args, check_runner, source)
    identity = _real_identity(args, check_runner, prefix)
    _print_plan(args, prefix, versions_dir)
    if args.check_only:
        print(f"service identity: {identity.service_user}:{identity.service_group}")
        print(f"device group: {identity.device_group}")
        print(f"CAN-FD id: {identity.can_usb_id}; IMU id: {identity.imu_usb_id}")
        return 0
    runner = Runner(dry_run=args.dry_run, verbose=args.verbose)
    if args.rollback:
        return _rollback(
            runner, prefix, versions_dir, source, mode="real", identity=identity
        )
    legacy = prefix.exists() and prefix.is_dir() and not prefix.is_symlink()
    if legacy and not args.adopt:
        raise LayoutError(
            f"{prefix} is a directory from an older install; pass --adopt to "
            "move it into the version directory before switching"
        )
    if args.dry_run:
        print("dry run: build, stage, preserve config, provision host, switch")
        return 0

    _update_submodules(runner, source, args.skip_submodules)
    build_dir = (
        Path(args.build_dir).expanduser().absolute()
        if getattr(args, "build_dir", None)
        else source / "build/robot"
    )
    _build(runner, args, source, build_dir=build_dir, identity=identity)
    staging, staged = _stage(runner, args, source, build_dir, prefix)
    version_dir: Path | None = None
    switched = False
    try:
        revision, _ = _revision(runner, source)
        version_dir = versions_dir / layout.build_id(revision)
        package_files = _assemble(runner, args, staged, version_dir, sudo=True)
        old_root = layout.current_target(prefix)
        if old_root is None and legacy:
            old_root = prefix
        copied = _migrate_config(args, source, version_dir, old_root)
        _manifest(
            args,
            source,
            version_dir,
            runner,
            identity=identity,
            copied=copied,
            package_files=package_files,
        )
        runner.run(["chown", "-R", "root:root", str(version_dir)], sudo=True)
        _log("provisioning host state")
        host.provision(
            runner,
            version_dir,
            identity,
            boot_namespace=not args.no_boot_namespace,
            migrate_user=args.migrate_user,
        )
        adopted = None
        if legacy:
            _log(f"adopting the legacy prefix {prefix}")
            adopted = layout.adopt_legacy_prefix(
                runner, prefix, versions_dir, sudo=True
            )
        try:
            layout.atomic_switch(runner, prefix, version_dir, sudo=True)
        except BaseException:
            if adopted is not None and not prefix.exists():
                runner.run(["mv", str(adopted), str(prefix)], sudo=True)
            raise
        switched = True
        try:
            _verify(runner, prefix, source, mode="real", identity=identity)
        except BaseException:
            # A legacy directory is moved before the switch, so old_root names
            # the path that now points at the new version. Roll back to the
            # adopted directory itself, never to the prefix path.
            previous = adopted if adopted is not None else old_root
            if previous is not None and previous.is_dir():
                layout.atomic_switch(runner, prefix, previous, sudo=True)
            raise
        layout.prune_versions(runner, versions_dir, args.keep, version_dir, sudo=True)
        _link_launcher(runner, args, prefix)
        print(f"installed {version_dir.name} at {prefix}")
        print(f"configured run file: {prefix}/etc/irmv/run.json")
        return 0
    finally:
        shutil.rmtree(staging, ignore_errors=True)
        if version_dir is not None and not switched:
            layout.remove_tree(runner, version_dir, sudo=True)


def run_sim(args: argparse.Namespace) -> int:
    source = _source(args)
    prefix = _prefix(args)
    versions_dir = _versions_dir(args, prefix)
    check_runner = Runner(verbose=args.verbose)
    _preflight_common(args, check_runner, source)
    _print_plan(args, prefix, versions_dir)
    if args.check_only:
        return 0
    runner = Runner(dry_run=args.dry_run, verbose=args.verbose)
    if args.rollback:
        return _rollback(
            runner, prefix, versions_dir, source, mode="sim", identity=None
        )
    legacy = prefix.exists() and prefix.is_dir() and not prefix.is_symlink()
    if legacy and not args.adopt:
        raise LayoutError(
            f"{prefix} is a directory from an older install; pass --adopt to "
            "move it into the version directory before switching"
        )
    if args.dry_run:
        print("dry run: create venv, build, stage, preserve config, switch")
        return 0

    _update_sim_submodules(runner, source, args.skip_submodules)
    interpreter = _run_venv(runner, args, source)
    build_dir = (
        Path(args.build_dir).expanduser().absolute()
        if getattr(args, "build_dir", None)
        else source / "build/sim"
    )
    _build(
        runner,
        args,
        source,
        build_dir=build_dir,
        simulation_python=interpreter,
    )
    staging, staged = _stage(runner, args, source, build_dir, prefix)
    version_dir: Path | None = None
    switched = False
    try:
        revision, _ = _revision(runner, source)
        version_dir = versions_dir / layout.build_id(revision)
        package_files = _assemble(runner, args, staged, version_dir, sudo=False)
        old_root = layout.current_target(prefix)
        if old_root is None and legacy:
            old_root = prefix
        copied = _migrate_config(args, source, version_dir, old_root)
        _manifest(
            args,
            source,
            version_dir,
            runner,
            identity=None,
            copied=copied,
            package_files=package_files,
        )
        adopted = None
        if legacy:
            _log(f"adopting the legacy prefix {prefix}")
            adopted = layout.adopt_legacy_prefix(
                runner, prefix, versions_dir, sudo=False
            )
        try:
            layout.atomic_switch(runner, prefix, version_dir, sudo=False)
        except BaseException:
            if adopted is not None and not prefix.exists():
                runner.run(["mv", str(adopted), str(prefix)], sudo=False)
            raise
        switched = True
        try:
            _verify(runner, prefix, source, mode="sim", identity=None)
        except BaseException:
            previous = old_root if old_root is not None else adopted
            if previous is not None and previous.is_dir():
                layout.atomic_switch(runner, prefix, previous, sudo=False)
            raise
        layout.prune_versions(runner, versions_dir, args.keep, version_dir, sudo=False)
        _link_launcher(runner, args, prefix)
        print(f"installed {version_dir.name} at {prefix}")
        print(f"configured run file: {prefix}/etc/irmv/run.json")
        print(f"start: {prefix}/bin/irmv start --sim")
        print(f"update: python3 {source}/tools/install_sdk.py sim")
        return 0
    finally:
        shutil.rmtree(staging, ignore_errors=True)
        if version_dir is not None and not switched:
            layout.remove_tree(runner, version_dir, sudo=False)
