#!/usr/bin/env python3
"""Contract of tools/sdk_launch.py with fake children.

Usage: launcher_test.py <source directory>
"""

import json
import os
import pty
import re
import signal
import subprocess
import sys
import tempfile
import textwrap
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "support"))
from config_layers import write_deployment  # noqa: E402


def write(path: Path, body: str) -> None:
    path.write_text(textwrap.dedent(body), "utf-8")
    path.chmod(0o755)


def run_launcher(
    source: Path,
    workspace: Path,
    runtime: Path,
    application: Path,
    timeout: str = "2",
    config: Path | None = None,
    extra: tuple[str, ...] = (),
):
    environment = dict(os.environ)
    environment["IRMV_LAUNCH_TIMEOUT_S"] = timeout
    environment["IRMV_LAUNCH_LOG_DIR"] = str(workspace / "launcher-logs")
    return subprocess.run(
        [
            sys.executable,
            str(source / "tools/sdk_launch.py"),
            "--config",
            str(config or source / "config/fake/run.json"),
            "--runtime",
            str(runtime),
            "--application",
            str(application),
            *extra,
        ],
        text=True,
        capture_output=True,
        env=environment,
        timeout=30,
    )


def kill_reported_runtime(output: str) -> None:
    match = re.search(r"pid (\d+)", output)
    if match:
        try:
            os.kill(int(match.group(1)), signal.SIGKILL)
        except ProcessLookupError:
            pass


def main() -> int:
    source = Path(sys.argv[1]).resolve()
    real_runtime = Path(sys.argv[2]) if len(sys.argv) > 2 else None
    real_application = Path(sys.argv[3]) if len(sys.argv) > 3 else None
    with tempfile.TemporaryDirectory(prefix="irmv-launcher-") as directory:
        workspace = Path(directory)
        runtime = workspace / "fake_runtime.py"
        write(
            runtime,
            """\
            #!/usr/bin/env python3
            import sys, time
            print("INFO runtime started", flush=True)
            print("robot_runtime: startup ready", flush=True)
            print("robot_runtime: fault DriverError motor=test_right", flush=True)
            for seq in range(600):
                print('INFO State {state_seq=%d}' % seq, flush=True)
                time.sleep(0.05)
        """,
        )
        app = workspace / "fake_app.py"
        write(
            app,
            """\
            #!/usr/bin/env python3
            import sys
            sys.exit(7)
        """,
        )
        result = run_launcher(source, workspace, runtime, app)
        if result.stderr.count("fault DriverError motor=test_right") != 1:
            kill_reported_runtime(result.stdout)
            print("FAIL: post-start motor fault was not relayed once", result.stderr)
            return 1
        if result.returncode != 7:
            print(
                "FAIL: launcher returned %d, expected the application code 7\n%s\n%s"
                % (result.returncode, result.stdout, result.stderr)
            )
            return 1
        if "runtime is still running" not in result.stdout:
            print(
                "FAIL: the launcher did not report the surviving runtime\n"
                + result.stdout
            )
            return 1
        match = re.search(r"pid (\d+)", result.stdout)
        pid = int(match.group(1)) if match else None
        log_match = re.search(r"runtime diagnostics: (.*)", result.stdout)
        if not pid or not log_match:
            print(
                "FAIL: the launcher did not report the runtime pid and log\n"
                + result.stdout
            )
            return 1
        runtime_log = Path(log_match.group(1).strip())
        before = runtime_log.stat().st_size if runtime_log.exists() else 0
        # The application is gone and the launcher has exited. The runtime's
        # diagnostics destination must still exist and receive its state lines:
        # a pipe would have raised SIGPIPE on the first write after the reader
        # disappeared, which would now show as a dead pid or a frozen log.
        time.sleep(0.5)
        if not runtime_log.exists() or runtime_log.stat().st_size <= before:
            print(
                "FAIL: runtime diagnostics stopped after the launcher exited\n"
                + result.stdout
            )
            return 1
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            print(
                "FAIL: the runtime exited after the launcher exited, signal %s\n"
                % result.returncode
            )
            return 1
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

        # --stop-all is the explicit whole-system request: after the
        # application exits, the launcher sends the runtime SIGTERM and waits
        # for it instead of reporting a surviving pid.
        stopped = run_launcher(source, workspace, runtime, app, extra=("--stop-all",))
        if stopped.returncode != 7:
            print(
                "FAIL: --stop-all changed the application's exit code to %d\n%s\n%s"
                % (stopped.returncode, stopped.stdout, stopped.stderr)
            )
            return 1
        if (
            "--stop-all requested" not in stopped.stdout
            or "runtime exited with" not in stopped.stdout
            or "did not stop within" in stopped.stdout
        ):
            print(
                "FAIL: --stop-all did not stop the runtime\n"
                + stopped.stdout
                + stopped.stderr
            )
            return 1

        slow = workspace / "slow_runtime.py"
        write(
            slow,
            """\
            #!/usr/bin/env python3
            import time
            time.sleep(30)
        """,
        )
        failed = run_launcher(source, workspace, slow, app, timeout="0.3")
        if failed.returncode == 0:
            print(
                "FAIL: a runtime that never became ready was reported ready\n"
                + failed.stdout
            )
            return 1
        if "did not become ready" not in failed.stderr:
            print("FAIL: the failure message is missing\n" + failed.stderr)
            return 1

        # A signal to the launcher reaches the application only. The runtime is
        # in its own session and must survive.
        marker = workspace / "app-started"
        signal_app = workspace / "signal_app.py"
        write(
            signal_app,
            f"""\
            #!/usr/bin/env python3
            import signal, sys, time
            from pathlib import Path
            Path({str(marker)!r}).write_text("started")
            def stop(signum, frame):
                sys.exit(0)
            signal.signal(signal.SIGTERM, stop)
            signal.signal(signal.SIGINT, stop)
            time.sleep(30)
        """,
        )
        environment = dict(os.environ)
        environment["IRMV_LAUNCH_TIMEOUT_S"] = "3"
        launcher = subprocess.Popen(
            [
                sys.executable,
                str(source / "tools/sdk_launch.py"),
                "--config",
                str(source / "config/fake/run.json"),
                "--runtime",
                str(runtime),
                "--application",
                str(signal_app),
            ],
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            env=environment,
        )
        deadline = time.monotonic() + 10
        while not marker.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not marker.exists():
            launcher.kill()
            print("FAIL: the application never started")
            return 1
        launcher.send_signal(signal.SIGTERM)
        output, errors = launcher.communicate(timeout=15)
        if "runtime is still running" not in output:
            print(
                "FAIL: the launcher did not report the surviving runtime\n"
                + output
                + errors
            )
            return 1
        match = re.search(r"pid (\d+)", output)
        if match:
            try:
                os.kill(int(match.group(1)), signal.SIGKILL)
            except ProcessLookupError:
                pass

        # An application that cannot be started is reported while the runtime
        # stays alive.
        missing = workspace / "no-such-application"
        broken = run_launcher(source, workspace, runtime, missing)
        if broken.returncode != 1 or "runtime is still running" not in broken.stderr:
            print(
                "FAIL: an application start failure was not reported\n"
                + broken.stdout
                + broken.stderr
            )
            return 1
        match = re.search(r"pid (\d+)", broken.stderr)
        if match:
            try:
                os.kill(int(match.group(1)), signal.SIGKILL)
            except ProcessLookupError:
                pass

        # The legend is flushed before the application starts, so a piped or
        # redirected stdout cannot hold it until the launcher exits and let the
        # application's output overtake it.
        marker_app = workspace / "marker_app.py"
        write(
            marker_app,
            """\
            #!/usr/bin/env python3
            import sys
            print("application-marker", flush=True)
            sys.exit(0)
        """,
        )
        ordered = run_launcher(source, workspace, runtime, marker_app)
        try:
            legend_at = ordered.stdout.find("sdk_launch: keys:")
            marker_at = ordered.stdout.find("application-marker")
            if legend_at < 0 or marker_at < 0 or legend_at > marker_at:
                print(
                    "FAIL: the key legend is missing or was not flushed before "
                    "the application\n" + ordered.stdout + ordered.stderr
                )
                return 1
        finally:
            kill_reported_runtime(ordered.stdout + ordered.stderr)

        if real_runtime and real_runtime.is_file():
            fault_config = workspace / "fault-start.json"
            config = json.loads((source / "config/fake/run.json").read_text())
            config["telemetry"]["directory"] = str(workspace / "fault-logs")
            config["dds"]["domain"] = 20 + (os.getpid() % 60)
            write_deployment(source / "config/fake/run.json", fault_config, config)
            fault_runtime = workspace / "fault_runtime.py"
            scenario = workspace / "disconnected.json"
            scenario.write_text(
                json.dumps(
                    {
                        "entries": [
                            {
                                "elapsed_us": 0,
                                "feedback": {"joints": [{"connected": False}]},
                            }
                        ]
                    }
                ),
                "utf-8",
            )
            write(
                fault_runtime,
                f"""\
                #!/usr/bin/env python3
                import os, sys
                runtime = {str(real_runtime.resolve())!r}
                args = [runtime, *sys.argv[1:], "--fake-scenario", {str(scenario)!r}]
                os.execv(runtime, args)
                """,
            )
            started = time.monotonic()
            faulted = run_launcher(
                source, workspace, fault_runtime, marker_app, "10", fault_config
            )
            if (
                time.monotonic() - started >= 5
                or faulted.returncode != 1
                or "startup failed: FeedbackInvalid (JointDisconnected)"
                not in faulted.stderr
                or "JointDisconnected) joint=test_left" not in faulted.stderr
                or "check robot power and CAN connections" not in faulted.stderr
                or "runtime exited with 0" not in faulted.stderr
                or "application-marker" in faulted.stdout
            ):
                kill_reported_runtime(faulted.stderr)
                print(
                    "FAIL: a startup fault did not stop launch and reap the runtime "
                    "before the readiness timeout\n" + faulted.stdout + faulted.stderr
                )
                return 1

        # A velocity action may be bound on its own; the label must name that
        # direction rather than the pair.
        config = json.loads((source / "config/fake/run.json").read_text())
        del config["input"]["bindings"]["velocity_forward"]
        one_way = workspace / "one-way.json"
        write_deployment(source / "config/fake/run.json", one_way, config)
        single = run_launcher(source, workspace, runtime, app, config=one_way)
        try:
            if (
                "s=backward" not in single.stdout
                or "s=forward/backward" in single.stdout
            ):
                print(
                    "FAIL: a single velocity binding was labelled as a pair\n"
                    + single.stdout
                    + single.stderr
                )
                return 1
        finally:
            kill_reported_runtime(single.stdout + single.stderr)

        # --arm-real is forwarded to the runtime only, never to the
        # application.
        runtime_argv = workspace / "runtime-argv.json"
        app_argv = workspace / "app-argv.json"
        argv_runtime = workspace / "argv_runtime.py"
        write(
            argv_runtime,
            f"""\
            #!/usr/bin/env python3
            import json, sys, time
            from pathlib import Path
            Path({str(runtime_argv)!r}).write_text(json.dumps(sys.argv[1:]))
            print("robot_runtime: startup ready", flush=True)
            time.sleep(30)
        """,
        )
        argv_app = workspace / "argv_app.py"
        app_mask = workspace / "app-signal-mask.json"
        write(
            argv_app,
            f"""\
            #!/usr/bin/env python3
            import json, signal, sys
            from pathlib import Path
            Path({str(app_argv)!r}).write_text(json.dumps(sys.argv[1:]))
            blocked = signal.pthread_sigmask(signal.SIG_BLOCK, set())
            Path({str(app_mask)!r}).write_text(
                json.dumps(sorted(int(signum) for signum in blocked))
            )
        """,
        )
        armed = run_launcher(
            source, workspace, argv_runtime, argv_app, extra=("--arm-real",)
        )
        try:
            runtime_received = json.loads(runtime_argv.read_text("utf-8"))
            application_received = json.loads(app_argv.read_text("utf-8"))
            application_mask = json.loads(app_mask.read_text("utf-8"))
            if "--arm-real" not in runtime_received:
                print(
                    "FAIL: --arm-real was not forwarded to the runtime\n"
                    + armed.stdout
                    + armed.stderr
                )
                return 1
            if "--arm-real" in application_received:
                print(
                    "FAIL: --arm-real leaked to the application\n"
                    + armed.stdout
                    + armed.stderr
                )
                return 1
            if "--config" not in application_received:
                print(
                    "FAIL: the application lost the shared arguments\n"
                    + armed.stdout
                    + armed.stderr
                )
                return 1
            if signal.SIGINT in application_mask or signal.SIGTERM in application_mask:
                print(
                    "FAIL: the application inherited the launcher's blocked "
                    "signal mask\n" + armed.stdout + armed.stderr
                )
                return 1
        finally:
            kill_reported_runtime(armed.stdout + armed.stderr)

        # Failed activation tears down the runtime. It cannot supervise Fault.
        failed_arm = workspace / "failed_arm.py"
        write(
            failed_arm,
            """\
            #!/usr/bin/env python3
            print("robot_runtime: startup failed: motor enable refused", flush=True)
            """,
        )
        failed = run_launcher(
            source, workspace, failed_arm, marker_app, extra=("--arm-real",)
        )
        if (
            failed.returncode != 1
            or "application not started" not in failed.stderr
            or "application-marker" in failed.stdout
        ):
            print("FAIL: activation failure launched supervision", failed.stderr)
            return 1

        # Periodic Real feedback extends readiness beyond the silence timeout.
        pending = workspace / "motor_wait.py"
        write(
            pending,
            """\
            #!/usr/bin/env python3
            import time
            for _ in range(4):
                print("robot_runtime: feedback can4 0/1 NO FEEDBACK", flush=True)
                time.sleep(0.2)
            print("robot_runtime: startup ready", flush=True)
            time.sleep(60)
            """,
        )
        result = run_launcher(
            source,
            workspace,
            pending,
            marker_app,
            "0.5",
            extra=("--arm-real", "--stop-all"),
        )
        if (
            result.returncode != 0
            or "receive-only" not in result.stdout
            or result.stdout.count("can4 0/1 NO FEEDBACK") != 4
            or "application-marker" not in result.stdout
            or "runtime is still running" not in result.stdout
        ):
            kill_reported_runtime(result.stdout + result.stderr)
            print("FAIL: motor wait ended early", result.stdout, result.stderr)
            return 1

        silent = run_launcher(
            source, workspace, slow, marker_app, "0.3", extra=("--arm-real",)
        )
        if (
            silent.returncode != 1
            or "runtime exited with" not in silent.stderr
            or "application-marker" in silent.stdout
        ):
            print("FAIL: silent armed startup", silent.stdout, silent.stderr)
            return 1

        # A cancellation during an armed startup reaches the detached runtime
        # (its own handlers are installed before device access), the application
        # is never started, and the launcher does not claim a physical stop.
        runtime_started = workspace / "armed-runtime-started"
        runtime_stopped = workspace / "armed-runtime-stopped"
        armed_runtime = workspace / "armed_runtime.py"
        write(
            armed_runtime,
            f"""\
            #!/usr/bin/env python3
            import signal, sys, time
            from pathlib import Path
            def stop(signum, frame):
                Path({str(runtime_stopped)!r}).write_text(str(signum))
                sys.exit(0)
            signal.signal(signal.SIGTERM, stop)
            print("INFO armed runtime started", flush=True)
            Path({str(runtime_started)!r}).write_text("1")
            time.sleep(30)
        """,
        )
        armed_app_marker = workspace / "armed-app-started"
        armed_app = workspace / "armed_app.py"
        write(
            armed_app,
            f"""\
            #!/usr/bin/env python3
            from pathlib import Path
            Path({str(armed_app_marker)!r}).write_text("1")
        """,
        )
        environment = dict(os.environ)
        environment["IRMV_LAUNCH_TIMEOUT_S"] = "20"
        armed_launcher = subprocess.Popen(
            [
                sys.executable,
                str(source / "tools/sdk_launch.py"),
                "--config",
                str(source / "config/fake/run.json"),
                "--runtime",
                str(armed_runtime),
                "--application",
                str(armed_app),
                "--arm-real",
            ],
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            env=environment,
        )
        deadline = time.monotonic() + 10
        while not runtime_started.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not runtime_started.exists():
            armed_launcher.kill()
            print("FAIL: the armed runtime never started")
            return 1
        armed_launcher.send_signal(signal.SIGTERM)
        try:
            output, errors = armed_launcher.communicate(timeout=40)
        except subprocess.TimeoutExpired:
            armed_launcher.kill()
            output, errors = armed_launcher.communicate()
            print(
                "FAIL: the armed launcher did not return after cancellation\n"
                + output
                + errors
            )
            return 1
        combined = output + errors
        if armed_launcher.returncode == 0:
            print(
                "FAIL: an armed startup cancellation exited successfully\n" + combined
            )
            return 1
        if not runtime_stopped.exists():
            print(
                "FAIL: the cancellation did not reach the detached runtime\n" + combined
            )
            return 1
        if armed_app_marker.exists():
            print("FAIL: the application started after the cancellation\n" + combined)
            return 1
        if "a physical stop is not confirmed" not in combined:
            print(
                "FAIL: the launcher claimed or omitted the physical stop state\n"
                + combined
            )
            return 1

        if (
            real_runtime
            and real_application
            and real_runtime.is_file()
            and real_application.is_file()
        ):
            config = json.loads((source / "config/fake/run.json").read_text())
            config["telemetry"]["directory"] = str(workspace / "real-logs")
            config["dds"]["domain"] = 20 + (os.getpid() % 60)
            real_config = workspace / "real.json"
            write_deployment(source / "config/fake/run.json", real_config, config)
            environment = dict(os.environ)
            environment["IRMV_LAUNCH_TIMEOUT_S"] = "20"
            master, slave = pty.openpty()
            real = subprocess.Popen(
                [
                    sys.executable,
                    str(source / "tools/sdk_launch.py"),
                    "--config",
                    str(real_config),
                    "--runtime",
                    str(real_runtime),
                    "--application",
                    str(real_application),
                ],
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                stdin=slave,
                env=environment,
            )
            os.close(slave)
            time.sleep(5)
            if real.poll() is not None:
                output, errors = real.communicate()
                print(
                    "FAIL: the real dual-process launcher exited early\n"
                    + output
                    + errors
                )
                return 1
            real.send_signal(signal.SIGTERM)
            output, errors = real.communicate(timeout=20)
            os.close(master)
            if "runtime is still running" not in output:
                print(
                    "FAIL: the real runtime did not survive the launcher "
                    "signal\n" + output + errors
                )
                return 1
            match = re.search(r"pid (\d+)", output)
            if match:
                try:
                    os.kill(int(match.group(1)), signal.SIGKILL)
                except ProcessLookupError:
                    pass

    print("launcher contract passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
