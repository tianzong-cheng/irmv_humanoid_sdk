#!/usr/bin/env python3
"""Start the configured IRMV SDK run from an installed prefix."""

import argparse
import json
import os
import selectors
import signal
import subprocess
import sys
import tempfile
from pathlib import Path

from irmv_console import notice

BIN = Path(__file__).resolve().parent
DEFAULT_CONFIG = "@IRMV_LAUNCH_CONFIG@"
SIMULATION_PYTHON = "@IRMV_SIMULATION_PYTHON@"
REAL_ENABLED = "@IRMV_ENABLE_REAL_BACKEND@" in ("ON", "TRUE", "1")
VIEWER_FLAGS = {
    "viewer": "open the GLFW simulation window with keyboard controls",
    "camera-follow": "start with the camera following the robot base (requires --viewer)",
    "no-shadow": "disable ground shadows to reduce rendering cost (requires --viewer)",
}


class JsonNumber:
    def __init__(self, token):
        self.token = token


def executable(path):
    if not path.is_file() or not os.access(path, os.X_OK):
        raise ValueError(f"missing executable: {path}")
    return str(path)


def require_network_namespace(path):
    """Refuse to start unless this process is in the named network namespace.

    systemd may silently ignore a failed setns for NetworkNamespacePath, so the
    installed launcher checks the namespace it actually inherited before it
    spawns the runtime, application, Studio or simulation launcher. This is a
    read-only comparison; it changes no namespace and needs no privilege.
    """
    target = Path(path)
    try:
        matches = os.path.samefile("/proc/self/ns/net", target)
    except FileNotFoundError:
        raise ValueError(
            f"required network namespace does not exist: {target}"
        ) from None
    except PermissionError:
        raise ValueError(
            f"required network namespace is not readable: {target}"
        ) from None
    except OSError as error:
        raise ValueError(
            f"cannot verify required network namespace {target}: {error}"
        ) from error
    if not matches:
        raise ValueError(
            f"required network namespace does not match {target}; "
            "run the SDK in the provisioned namespace"
        )


def namespace_links():
    # Netlink sees the process namespace even when sysfs is a host mount.
    result = subprocess.run(
        ["/usr/sbin/ip", "-j", "-d", "link", "show"],
        capture_output=True,
        text=True,
    )
    if result.returncode:
        raise ValueError(f"cannot inspect robot namespace: {result.stderr.strip()}")
    return json.loads(result.stdout)


def check_robot_links(run, instance, links):
    dds = run.get("dds")
    buses = instance.get("buses")
    if not isinstance(dds, dict) or dds.get("interface") != "lo":
        raise ValueError("isolated Real deployment requires DDS on lo")
    if not isinstance(buses, dict) or not buses:
        raise ValueError("isolated Real deployment requires configured CAN buses")
    found = {link["ifname"]: link for link in links}
    expected = {"lo", *buses}
    if set(found) != expected:
        raise ValueError(
            f"robot namespace missing {sorted(expected - found.keys())}, "
            f"unexpected {sorted(found.keys() - expected)}. "
            "Check irmv-can-netns before launching."
        )
    if found["lo"]["link_type"] != "loopback" or "UP" not in found["lo"]["flags"]:
        raise ValueError("robot namespace loopback is down")
    for name in buses:
        link = found[name]
        kind = link.get("linkinfo", {}).get("info_kind")
        if link.get("link_type") != "can" or kind != "can":
            raise ValueError(f"{name} is not a physical SocketCAN interface")


def with_studio(studio, command, environment, records_root, config, simulation=None):
    records_root.mkdir(parents=True, exist_ok=True)
    pending_signal = None

    def on_signal(signum, _frame):
        nonlocal pending_signal
        pending_signal = signum

    with tempfile.TemporaryDirectory(prefix="irmv-web-", dir="/tmp") as directory:
        socket = str(Path(directory) / "live.sock")
        environment["IRMV_WEB_TELEMETRY_SOCKET"] = socket
        studio_args = [
            studio,
            "--config",
            str(Path(config).resolve()),
            "--records-root",
            str(records_root),
            "--data-dir",
            directory,
        ]
        if simulation is not None:
            studio_args += ["--simulation", str(simulation)]
        old_int = signal.signal(signal.SIGINT, on_signal)
        old_term = signal.signal(signal.SIGTERM, on_signal)
        service = None
        try:
            service = subprocess.Popen(
                studio_args,
                stdout=subprocess.PIPE,
                text=True,
                start_new_session=True,
            )
            with selectors.DefaultSelector() as selector:
                selector.register(service.stdout, selectors.EVENT_READ)
                if not selector.select(timeout=10):
                    raise ValueError("Studio did not report readiness")
                url = service.stdout.readline().strip()
            if pending_signal is not None:
                return 128 + pending_signal
            if not url.startswith("http://127.0.0.1:") or service.poll() is not None:
                raise ValueError("Studio failed to start")
            notice("Studio", url, level="ready")
            child = subprocess.Popen(command, env=environment)
            browser = None
            if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
                try:
                    browser = subprocess.Popen(
                        ["xdg-open", url],
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        start_new_session=True,
                    )
                except OSError:
                    pass  # The printed URL remains usable without a browser opener.
            service_reported = False
            while True:
                if pending_signal is not None:
                    signum, pending_signal = pending_signal, None
                    child.send_signal(signum)
                try:
                    code = child.wait(timeout=0.25)
                    return code if code >= 0 else 128 - code
                except subprocess.TimeoutExpired:
                    if browser is not None and browser.poll() is not None:
                        browser = None
                    if not service_reported and service.poll() is not None:
                        print(
                            "irmv-sdk: Studio stopped; SDK is still running",
                            file=sys.stderr,
                            flush=True,
                        )
                        service_reported = True
        finally:
            try:
                if service is not None:
                    if service.poll() is None:
                        service.terminate()
                        try:
                            service.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            service.kill()
                            service.wait()
                    service.stdout.close()
            finally:
                signal.signal(signal.SIGINT, old_int)
                signal.signal(signal.SIGTERM, old_term)


def main():
    parser = argparse.ArgumentParser(prog="irmv-sdk", description=__doc__)
    parser.add_argument(
        "--simulation", type=Path, help="simulate this run with a separate profile"
    )
    parser.add_argument("--config", type=Path, help="override the run configuration")
    parser.add_argument("--domain", type=int, help="override the configured DDS domain")
    parser.add_argument(
        "--arm-real",
        action="store_true",
        help="authorize the Real backend for this run; it is forwarded to the "
        "runtime only and is refused for Fake/Sim",
    )
    parser.add_argument(
        "--web",
        action="store_true",
        help="enable live Studio telemetry; Real uses the separate host Studio service",
    )
    parser.add_argument(
        "--locomotion-source",
        choices=["none", "local"],
        help="enable or disable local ONNX locomotion; External is entered by key",
    )
    parser.add_argument(
        "--stop-all",
        action="store_true",
        help="after the application exits, stop the runtime instead of "
        "leaving it running; the simulation launcher closes its runtime-only "
        "session through the coordinator's ordered shutdown",
    )
    parser.add_argument(
        "--require-network-namespace",
        type=Path,
        metavar="PATH",
        help="fail before starting any child unless PATH is the network "
        "namespace this process actually inherited",
    )
    for flag, help_text in VIEWER_FLAGS.items():
        parser.add_argument("--" + flag, action="store_true", help=help_text)
    args = parser.parse_args()
    if not args.viewer and (args.camera_follow or args.no_shadow):
        parser.error("--camera-follow and --no-shadow require --viewer")
    try:
        if args.require_network_namespace is not None:
            require_network_namespace(args.require_network_namespace)
        config = args.config or (BIN / DEFAULT_CONFIG if DEFAULT_CONFIG else None)
        if config is None or not config.is_file():
            raise ValueError(
                f"run config not found: {config or '(not configured)'}; provision it or pass --config"
            )
        config = config.resolve()
        with config.open(encoding="utf-8") as stream:
            data = json.load(stream, parse_float=JsonNumber)
        if not isinstance(data, dict):
            raise ValueError(f"{config}: expected a JSON object")
        instance_ref = data.get("robot_instance")
        if not isinstance(instance_ref, str) or not instance_ref:
            raise ValueError(f"{config}: expected robot_instance")
        instance_path = (config.parent / instance_ref).resolve()
        unit = json.loads(
            instance_path.read_text(encoding="utf-8"), parse_float=JsonNumber
        )
        if not isinstance(unit, dict):
            raise ValueError(f"{instance_path}: expected a JSON object")
        if args.simulation is not None:
            if args.config is None:
                raise ValueError("--simulation requires --config")
            args.simulation = args.simulation.resolve()
            if not args.simulation.is_file():
                raise ValueError(f"simulation config not found: {args.simulation}")
            backend = "sim"
        else:
            backend = data.get("backend", unit.get("backend", "real"))
            if "backend" in data and backend != "fake":
                raise ValueError("run.backend only supports fake")
            if backend == "sim" or "simulation" in unit:
                raise ValueError(
                    "select simulation with --config RUN --simulation PATH"
                )
            if backend not in ("fake", "real"):
                raise ValueError(f"{instance_path}: invalid legacy backend")
        if backend == "real" and not REAL_ENABLED:
            raise ValueError(
                "this SDK installation does not include the Real backend. For simulation use --config RUN --simulation PATH"
            )
        if backend == "real" and not args.arm_real:
            raise ValueError("a Real run requires --arm-real from the operator")
        if backend != "real" and args.arm_real:
            raise ValueError("--arm-real is only valid for the real backend")
        if REAL_ENABLED and args.config is None and backend != "real":
            raise ValueError(
                "configure a Real run or choose a config explicitly with --config"
            )
        if backend == "real":
            if args.require_network_namespace is None:
                require_network_namespace("/run/netns/irmv-dds")
            check_robot_links(data, unit, namespace_links())
        viewer = [
            "--" + flag
            for flag in VIEWER_FLAGS
            if getattr(args, flag.replace("-", "_"))
        ]
        if viewer and backend != "sim":
            raise ValueError("viewer options require the sim backend")
        common = [
            "--config",
            str(config),
            "--runtime",
            executable(BIN / "robot_runtime"),
            "--application",
            executable(BIN / "application"),
        ]
        if args.domain is not None:
            common += ["--domain", str(args.domain)]
        if args.arm_real:
            # Runtime-only: sdk_launch forwards this to robot_runtime and never
            # to the application.
            common += ["--arm-real"]
        if args.locomotion_source is not None:
            common += ["--locomotion-source", args.locomotion_source]
        if args.stop_all:
            common += ["--stop-all"]
        if backend == "sim":
            if args.simulation is not None:
                common += ["--simulation", str(args.simulation)]
            launcher = executable(BIN / "sim_launch.py")
            if not SIMULATION_PYTHON:
                raise ValueError(
                    "set IRMV_SIMULATION_PYTHON when configuring the SDK installation"
                )
            python = executable(BIN / SIMULATION_PYTHON)
            # The launcher resolves the model-selected URDF and prepares a
            # private run snapshot on every start; this process must not copy
            # the layers itself, because a copied model would rebase a relative
            # urdf_path against the private directory.
            command = [launcher, *common, "--python", python, *viewer]
        else:
            command = [executable(BIN / "sdk_launch.py"), *common]
        environment = os.environ.copy()
        environment.pop("IRMV_WEB_TELEMETRY_SOCKET", None)
        if args.web:
            telemetry = data.get("telemetry", {})
            if not isinstance(telemetry, dict):
                raise ValueError(f"{config}: invalid telemetry")
            recorder = telemetry.get("recorder", {})
            if not isinstance(recorder, dict):
                raise ValueError(f"{config}: invalid telemetry.recorder")
            if recorder.get("enabled") is not True:
                raise ValueError(
                    "--web requires telemetry.recorder.enabled=true in the run configuration"
                )
            if backend == "real":
                command += ["--web-telemetry-socket", "/run/irmv-telemetry/live.sock"]
                notice(
                    "Studio",
                    "Real telemetry enabled; open Studio on the host "
                    "(irmv-studio.service), not inside irmv-dds.",
                )
                os.execve(command[0], command, environment)
            root = recorder.get("directory")
            if root is None:
                root = telemetry.get("directory", "logs")
            if not isinstance(root, str) or not root:
                raise ValueError(f"{config}: invalid recorder directory")
            studio = executable(BIN / "irmv_experiment_web")
            return with_studio(
                studio,
                command,
                environment,
                Path(root).resolve(),
                config,
                args.simulation,
            )
        os.execve(command[0], command, environment)
    except (OSError, ValueError) as error:
        print(f"irmv-sdk: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
