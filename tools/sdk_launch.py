#!/usr/bin/env python3
"""Start the runtime and the supervising application as two processes.

The launcher owns only the start-up order:

1. start ``robot_runtime`` with the given configuration and domain;
2. wait for readiness or a latched Real fault that can be supervised;
3. start ``application`` with the same configuration;
4. if the application exits or fails to start, leave the runtime running and
   report its pid. The runtime is never killed here: its ZeroTorque close is the
   ordered shutdown of the lower layer, and only an explicit signal to the
   runtime may end it.

Usage:
  sdk_launch.py --config PATH [--domain N] [--arm-real]
                [--locomotion-source none|local]
                [--runtime PATH] [--application PATH]
                [--web-telemetry-socket PATH]
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from collections.abc import Callable, Iterator
from pathlib import Path

START_TIMEOUT_S = float(os.environ.get("IRMV_LAUNCH_TIMEOUT_S", "20"))
STARTUP_PREFIX = "robot_runtime: startup "

# One line of the key legend per group. The order is the order an operator uses
# them: the stop, the modes, then the intent. Labels are the behaviour names the
# application prints, so a key can be matched to a status line.
MODE_KEYS = (
    ("emergency_stop", "emergency stop"),
    ("damping", "damping"),
    ("initialize", "initialize"),
    ("start_locomotion", "locomotion"),
    ("start_external", "External"),
    ("zero_torque", "zero torque"),
    ("bench", "Bench (restart to regain control)"),
    ("reset", "reset"),
    ("exit", "exit"),
)
VELOCITY_PAIRS = (
    (("velocity_forward", "forward"), ("velocity_backward", "backward")),
    (("velocity_left", "left"), ("velocity_right", "right")),
    (("velocity_yaw_left", "yaw left"), ("velocity_yaw_right", "yaw right")),
)


def find_binary(name: str, explicit: str | None) -> str:
    if explicit:
        return explicit
    environment = os.environ.get("IRMV_BIN_DIR")
    candidates = []
    if environment:
        candidates.append(Path(environment) / name)
    here = Path(__file__).resolve()
    candidates.extend(
        [
            here.parent / name,
            here.parent.parent / "build" / name,
            here.parent.parent / "build-real" / name,
        ]
    )
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    found = shutil_which(name)
    if found:
        return found
    raise SystemExit(
        f"sdk_launch: cannot find {name}; pass --{name} or set IRMV_BIN_DIR"
    )


def shutil_which(name: str) -> str | None:
    for directory in os.environ.get("PATH", "").split(os.pathsep):
        candidate = Path(directory) / name
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    return None


def runtime_log_path() -> Path:
    """A diagnostics file the runtime owns for its whole life.

    The runtime must never write into a pipe whose reader is this launcher: a
    launcher exit would close that reader and the next runtime write would end
    the lower layer with SIGPIPE. The file is opened by the child and survives
    the launcher, so diagnostics and readiness remain observable after the
    upper process is gone.
    """
    configured = os.environ.get("IRMV_LAUNCH_LOG_DIR")
    directory = Path(configured) if configured else (Path.cwd() / "logs")
    directory.mkdir(parents=True, exist_ok=True)
    return directory / (
        "launcher_runtime_%d_%d.log" % (os.getpid(), int(time.time() * 1000))
    )


def read_log_tail(path: Path, count: int = 20) -> list[str]:
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return []
    return lines[-count:]


def configured_backend(config_path: str) -> str | None:
    """Best-effort selection for the key legend. The SDK validates the run."""
    try:
        document = json.loads(Path(config_path).read_text(encoding="utf-8"))
        instance_name = document["robot_instance"]
        if not isinstance(instance_name, str) or not instance_name:
            return None
        instance = json.loads(
            (Path(config_path).parent / instance_name).read_text(encoding="utf-8")
        )
        backend = document.get("backend", instance.get("backend", "real"))
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return backend if backend in ("fake", "real", "sim") else None


def render_key_legend(
    config_path: str,
    *,
    armed_real: bool = False,
    backend: str | None = None,
) -> list[str]:
    """Render the configured bindings as the lines printed before the app starts.

    The application owns the keyboard; the launcher only shows the configured
    keys and the effective defaults for External and Bench. Bench is advertised
    only for an armed Real run or the Sim backend, which can latch drive-disable.
    """
    try:
        document = json.loads(Path(config_path).read_text(encoding="utf-8"))
        bindings = document["input"]["bindings"]
    except (OSError, ValueError, KeyError, TypeError):
        return []
    if not isinstance(bindings, dict):
        return []
    if backend is None:
        backend = configured_backend(config_path)
    bench_available = armed_real or backend == "sim"
    bindings.setdefault("start_external", "g")
    bindings.setdefault("bench", "b")

    def key_of(action: str) -> str | None:
        value = bindings.get(action)
        if not isinstance(value, str) or len(value) != 1:
            return None
        return "space" if value == " " else value

    modes = []
    for action, label in MODE_KEYS:
        if action == "bench" and not bench_available:
            continue
        key = key_of(action)
        if key is not None:
            modes.append("%s=%s" % (key, label))
    velocities = []
    for (first_action, first_label), (second_action, second_label) in VELOCITY_PAIRS:
        first = key_of(first_action)
        second = key_of(second_action)
        if first is not None and second is not None:
            velocities.append(
                "%s/%s=%s/%s" % (first, second, first_label, second_label)
            )
        elif first is not None:
            velocities.append("%s=%s" % (first, first_label))
        elif second is not None:
            velocities.append("%s=%s" % (second, second_label))

    lines = []
    if modes:
        lines.append("sdk_launch: keys: " + "  ".join(modes))
    if velocities:
        lines.append("sdk_launch: keys: " + "  ".join(velocities))
    return lines


class RuntimeDiagnostics:
    """Follow complete lines without tying the runtime to a launcher pipe."""

    def __init__(self, path: Path):
        self.path = path
        self.offset = 0

    def read(self) -> Iterator[str]:
        try:
            with self.path.open("r", encoding="utf-8", errors="replace") as log:
                log.seek(self.offset)
                while line := log.readline():
                    if not line.endswith("\n"):
                        break
                    self.offset = log.tell()
                    yield line
        except OSError:
            return

    def relay_faults(self) -> None:
        for line in self.read():
            if line.startswith(("robot_runtime: fault ", "robot_runtime: warning ")):
                print(line, end="", file=sys.stderr, flush=True)


def wait_startup(
    diagnostics: RuntimeDiagnostics,
    process: subprocess.Popen,
    timeout: float,
    cancelled: Callable[[], bool] | None = None,
) -> str | None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cancelled is not None and cancelled():
            return None
        for line in diagnostics.read():
            if line.startswith(("robot_runtime: fault ", "robot_runtime: warning ")):
                print(line, end="", file=sys.stderr, flush=True)
            if line.startswith("robot_runtime: feedback "):
                print(line, end="", flush=True)
                # Real reports progress every five seconds while passive.
                if cancelled is not None:
                    deadline = time.monotonic() + timeout
            if line.startswith(STARTUP_PREFIX):
                status = line.removeprefix(STARTUP_PREFIX).rstrip("\n")
                if status == "ready" or status.startswith(("failed: ", "fault: ")):
                    return status
        if process.poll() is not None:
            return None
        time.sleep(0.05)
    return None


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(add_help=True)
    parser.add_argument("--config", required=True)
    parser.add_argument("--domain", type=int, default=None)
    parser.add_argument("--locomotion-source", default=None, choices=["none", "local"])
    parser.add_argument("--runtime", default=None)
    parser.add_argument("--application", default=None)
    parser.add_argument(
        "--arm-real",
        action="store_true",
        help="forward the operator's Real arming authorization to the runtime "
        "only; the application never receives it",
    )
    parser.add_argument(
        "--web-telemetry-socket",
        default=None,
        help="explicitly enable the workbench live outlet for the two SDK "
        "processes; the launcher never starts the web service",
    )
    parser.add_argument(
        "--stop-all",
        action="store_true",
        help="after the application exits, also send the "
        "runtime SIGTERM (explicit whole-system stop)",
    )
    options = parser.parse_args(argv)

    runtime = find_binary("robot_runtime", options.runtime)
    application = find_binary("application", options.application)

    common = ["--config", options.config]
    if options.domain is not None:
        common += ["--domain", str(options.domain)]
    child_environment = os.environ.copy()
    if options.web_telemetry_socket is not None:
        # Only a user-requested socket is exported, and only to the two SDK
        # processes. The launcher does not start or supervise the web service.
        child_environment["IRMV_WEB_TELEMETRY_SOCKET"] = options.web_telemetry_socket

    # The authorization belongs to the runtime only. The application sees the
    # same configuration but never the arming flag.
    runtime_arguments = [runtime, *common]
    if options.arm_real:
        runtime_arguments.append("--arm-real")

    # An explicitly armed Real start is the one case where a launcher signal
    # during startup must reach the detached runtime: otherwise the launcher
    # dies while the runtime keeps arming. Forwarding only requests the runtime's
    # own stop; it does not claim the physical stop happened, and it cannot
    # interrupt a synchronous vendor call that is already in progress.
    runtime_process = None
    cancelled_signum = None

    def stop_before_application(signum, _frame):
        nonlocal cancelled_signum
        cancelled_signum = signum
        if runtime_process is not None:
            try:
                runtime_process.send_signal(signal.SIGTERM)
            except ProcessLookupError:
                pass

    if options.arm_real:
        signal.signal(signal.SIGINT, stop_before_application)
        signal.signal(signal.SIGTERM, stop_before_application)

    # The runtime lives in its own session and process group: a terminal Ctrl+C
    # reaches the launcher and the application, never the lower layer. Its
    # diagnostics go to a file, not a pipe: when this launcher exits, a pipe's
    # reader disappears and the runtime's next write raises SIGPIPE.
    log_path = runtime_log_path()
    with log_path.open("w", encoding="utf-8") as runtime_log:
        runtime_process = subprocess.Popen(
            runtime_arguments,
            stdin=subprocess.DEVNULL,
            stdout=runtime_log,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=child_environment,
        )
    print("sdk_launch: runtime diagnostics: %s" % log_path)
    if options.arm_real and cancelled_signum is not None:
        try:
            runtime_process.send_signal(signal.SIGTERM)
        except ProcessLookupError:
            pass

    diagnostics = RuntimeDiagnostics(log_path)

    def wait_for_startup_stop() -> None:
        try:
            runtime_status = runtime_process.wait(timeout=30)
            diagnostics.relay_faults()
            print(
                "sdk_launch: runtime exited with %s" % runtime_status,
                file=sys.stderr,
            )
        except subprocess.TimeoutExpired:
            print(
                "sdk_launch: runtime did not stop within 30 s; pid %d is still "
                "running" % runtime_process.pid,
                file=sys.stderr,
            )

    def abort_armed_start() -> int:
        print(
            "sdk_launch: startup cancelled before the application started; the "
            "runtime stop was requested, a physical stop is not confirmed",
            file=sys.stderr,
        )
        wait_for_startup_stop()
        return 128 + int(cancelled_signum)

    if options.arm_real:
        print(
            "sdk_launch: waiting for stable motor feedback in receive-only mode. "
            "Activation is automatic when ready. Ctrl+C cancels startup.",
            flush=True,
        )
    startup = wait_startup(
        diagnostics,
        runtime_process,
        START_TIMEOUT_S,
        (lambda: cancelled_signum is not None) if options.arm_real else None,
    )
    if (
        options.arm_real
        and startup is not None
        and startup.startswith("fault: ")
        and runtime_process.poll() is None
    ):
        print(
            f"sdk_launch: runtime in Fault: {startup.removeprefix('fault: ')}. "
            "Starting supervision. Recovery requires healthy feedback and Reset.",
            file=sys.stderr,
            flush=True,
        )
    elif startup != "ready":
        if options.arm_real and cancelled_signum is not None:
            return abort_armed_start()
        if startup is not None:
            print(
                f"sdk_launch: startup {startup}; application not started",
                file=sys.stderr,
            )
            runtime_process.send_signal(signal.SIGTERM)
            wait_for_startup_stop()
            return 1
        if options.arm_real and runtime_process.poll() is None:
            print(
                "sdk_launch: runtime stopped reporting startup progress. "
                "Requesting shutdown.",
                file=sys.stderr,
            )
            runtime_process.send_signal(signal.SIGTERM)
            wait_for_startup_stop()
            return 1
        state = (
            "exited with %s" % runtime_process.poll()
            if runtime_process.poll() is not None
            else "still running"
        )
        print(
            "sdk_launch: the runtime did not become ready (%s)" % state, file=sys.stderr
        )
        for line in read_log_tail(log_path):
            print("runtime: " + line, file=sys.stderr)
        if runtime_process.poll() is None:
            print(
                "sdk_launch: runtime pid %d left running" % runtime_process.pid,
                file=sys.stderr,
            )
        return 1

    app_arguments = [application, *common]
    if options.locomotion_source is not None:
        app_arguments += ["--locomotion-source", options.locomotion_source]

    application_process = None

    def forward(signum, _frame):
        # Signals for the upper layer only. The runtime is never stopped by the
        # launcher's own termination path.
        if application_process is None:
            return
        try:
            application_process.send_signal(signum)
        except ProcessLookupError:
            pass

    def start_application(preexec_fn=None) -> bool:
        nonlocal application_process
        for line in render_key_legend(options.config, armed_real=options.arm_real):
            print(line, flush=True)
        try:
            application_process = subprocess.Popen(
                app_arguments, env=child_environment, preexec_fn=preexec_fn
            )
        except OSError as error:
            print(
                "sdk_launch: the application did not start: %s" % error,
                file=sys.stderr,
            )
            print(
                "sdk_launch: runtime is still running, pid %d" % runtime_process.pid,
                file=sys.stderr,
            )
            return False
        signal.signal(signal.SIGINT, forward)
        signal.signal(signal.SIGTERM, forward)
        return True

    if options.arm_real:
        # Close the re-check -> legend -> Popen -> handler-swap window. A signal
        # that arrives here stays pending until the forwarding handler above is
        # installed, so it follows the post-start path instead of being lost
        # between the pre-application cancellation and the running application.
        # The child must not inherit the blocked mask: preexec_fn restores the
        # pre-block mask before exec.
        blocked = {signal.SIGINT, signal.SIGTERM}
        previous_mask = signal.pthread_sigmask(signal.SIG_BLOCK, blocked)
        try:
            if cancelled_signum is not None:
                return abort_armed_start()
            started = start_application(
                preexec_fn=lambda: signal.pthread_sigmask(
                    signal.SIG_SETMASK, previous_mask
                )
            )
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, previous_mask)
        if not started:
            return 1
    else:
        if not start_application():
            return 1

    while True:
        try:
            application_status = application_process.wait(timeout=0.1)
            break
        except subprocess.TimeoutExpired:
            diagnostics.relay_faults()
        except KeyboardInterrupt:
            forward(signal.SIGINT, None)
    diagnostics.relay_faults()

    runtime_status = runtime_process.poll()
    if runtime_status is None:
        print("sdk_launch: application exited with %d" % application_status)
        print(
            "sdk_launch: runtime is still running, pid %d; send it SIGTERM "
            "for the ordered ZeroTorque stop" % runtime_process.pid
        )
        if options.stop_all:
            print("sdk_launch: --stop-all requested; sending SIGTERM to the runtime")
            runtime_process.send_signal(signal.SIGTERM)
            try:
                runtime_status = runtime_process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                print(
                    "sdk_launch: the runtime did not stop within 30 s; pid "
                    "%d is still running" % runtime_process.pid,
                    file=sys.stderr,
                )
                return 1
            diagnostics.relay_faults()
            print("sdk_launch: runtime exited with %d" % runtime_status)
        # The default path leaves the runtime alive; it is a separate decision
        # to stop the machine, and its own ZeroTorque confirmation is the only
        # orderly close.
        return application_status
    print("sdk_launch: application exited with %d" % application_status)
    print("sdk_launch: runtime exited with %d" % runtime_status)
    return application_status


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
