#!/usr/bin/env python3
"""Contract of the installed SDK entry point without the source tree.

Usage: installed_launcher_test.py <build directory> <install bindir>

The launcher component is installed into an empty prefix under `DESTDIR`, so a
relative and an absolute `CMAKE_INSTALL_BINDIR` both stay inside the temporary
root. Its entry must answer `--help` with no PYTHONPATH and from a working
directory that is neither the source nor the build tree: `irmv_sdk.py` imports
`irmv_console` at module scope, so a prefix that ships the entry but not that
module fails before argparse.
"""

import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path


def installed_bin(root: Path, stage: Path, prefix: Path, bindir: str) -> Path:
    """The directory `install(PROGRAMS ... DESTINATION <bindir>)` wrote to.

    `DESTDIR` prefixes CMAKE_INSTALL_PREFIX, and an absolute bindir ignores the
    prefix. Both results must remain under `root`.
    """
    directory = Path(bindir)
    if directory.is_absolute():
        directory = stage / directory.relative_to("/")
    else:
        directory = stage / prefix.relative_to("/") / directory
    resolved = directory.resolve()
    if not resolved.is_relative_to(root.resolve()):
        raise ValueError(f"install bindir escapes the staging root: {resolved}")
    return resolved


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    build = Path(sys.argv[1]).resolve()
    bindir = sys.argv[2]
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        prefix = root / "prefix"
        stage = root / "stage"
        stage.mkdir()
        environment = dict(os.environ)
        environment["DESTDIR"] = str(stage)
        install = subprocess.run(
            [
                "cmake",
                "--install",
                str(build),
                "--prefix",
                str(prefix),
                "--component",
                "irmv-launcher",
            ],
            env=environment,
            capture_output=True,
            text=True,
        )
        if install.returncode != 0:
            print(install.stdout + install.stderr, file=sys.stderr)
            return 1

        try:
            bin_dir = installed_bin(root, stage, prefix, bindir)
        except ValueError as error:
            print(error, file=sys.stderr)
            return 1
        entry = bin_dir / "irmv-sdk"
        if not entry.is_file():
            print(f"the installed launcher is missing {entry}", file=sys.stderr)
            return 1

        environment.pop("PYTHONPATH", None)
        environment.pop("PYTHONHOME", None)
        work = root / "work"
        work.mkdir()
        help_run = subprocess.run(
            [str(entry), "--help"],
            cwd=str(work),
            env=environment,
            capture_output=True,
            text=True,
            timeout=30,
        )
        if help_run.returncode != 0:
            print(help_run.stdout + help_run.stderr, file=sys.stderr)
            return 1
        if "usage: irmv-sdk" not in help_run.stdout:
            print(
                "the installed entry did not answer --help as irmv-sdk\n"
                + help_run.stdout,
                file=sys.stderr,
            )
            return 1
        for option in (
            "--locomotion-source",
            "--stop-all",
            "--require-network-namespace",
        ):
            if option not in help_run.stdout:
                print(
                    f"the installed entry does not expose {option}\n" + help_run.stdout,
                    file=sys.stderr,
                )
                return 1

        # The installed entry has to do more than print help: it must resolve
        # the launcher next to itself, forward the run options, and return the
        # child's explicit exit code. Controlled executables replace the two
        # processes; no device, DDS peer or source tree is involved.
        runtime_socket = work / "runtime-socket"
        application_socket = work / "application-socket"
        runtime_argv = work / "runtime-argv.json"
        application_argv = work / "application-argv.json"
        runtime_stopped = work / "runtime-stopped"
        runtime = bin_dir / "robot_runtime"
        runtime.write_text(
            "#!/usr/bin/env python3\n"
            "import json, os, signal, sys, time\n"
            "from pathlib import Path\n"
            "def stop(signum, _frame):\n"
            f"    Path({str(runtime_stopped)!r}).write_text(str(signum))\n"
            "    sys.exit(0)\n"
            # Readiness is printed only after the stop handler is installed.
            "signal.signal(signal.SIGTERM, stop)\n"
            f"Path({str(runtime_argv)!r}).write_text(json.dumps(sys.argv[1:]))\n"
            f"Path({str(runtime_socket)!r}).write_text(os.getenv('IRMV_WEB_TELEMETRY_SOCKET', ''))\n"
            "print('robot_runtime: startup ready', flush=True)\n"
            "time.sleep(30)\n"
        )
        runtime.chmod(0o755)
        application = bin_dir / "application"
        application.write_text(
            "#!/usr/bin/env python3\n"
            "import json, os, sys\n"
            "from pathlib import Path\n"
            f"Path({str(application_argv)!r}).write_text(json.dumps(sys.argv[1:]))\n"
            f"Path({str(application_socket)!r}).write_text(os.getenv('IRMV_WEB_TELEMETRY_SOCKET', ''))\n"
            "os._exit(7)\n"
        )
        application.chmod(0o755)
        config = work / "run.json"
        config.write_text(json.dumps(dict(robot_instance="instance.json")) + "\n")
        (work / "instance.json").write_text(
            json.dumps(dict(schema_version=1, backend="fake")) + "\n"
        )
        environment["IRMV_LAUNCH_LOG_DIR"] = str(work / "logs")
        run = subprocess.run(
            [
                str(entry),
                "--config",
                str(config),
                "--stop-all",
                "--locomotion-source",
                "none",
                "--require-network-namespace",
                "/proc/self/ns/net",
            ],
            cwd=str(work),
            env=environment,
            capture_output=True,
            text=True,
            timeout=30,
        )
        if run.returncode != 7:
            print(
                "the installed entry did not return the application's explicit "
                f"exit code 7 (got {run.returncode})\n{run.stdout}{run.stderr}",
                file=sys.stderr,
            )
            return 1
        received = json.loads(application_argv.read_text())
        if received != [
            "--config",
            str(config),
            "--locomotion-source",
            "none",
        ]:
            print(
                "the installed entry did not forward the run options to the "
                f"application: {received}\n{run.stdout}{run.stderr}",
                file=sys.stderr,
            )
            return 1
        if "--locomotion-source" in json.loads(runtime_argv.read_text()):
            print(
                "the installed entry forwarded the source to the runtime\n"
                + run.stdout
                + run.stderr,
                file=sys.stderr,
            )
            return 1
        if not runtime_stopped.is_file():
            print(
                "the installed --stop-all did not stop the runtime\n"
                + run.stdout
                + run.stderr,
                file=sys.stderr,
            )
            return 1

        # The installed entry must check the namespace it actually inherited
        # before starting any child. A missing path and a regular file are both
        # rejected without spawning the runtime or application.
        for marker in (runtime_argv, application_argv):
            marker.unlink(missing_ok=True)
        regular_namespace = work / "not-a-netns"
        regular_namespace.write_text("not a network namespace\n")
        for description, namespace, expected in (
            ("missing", work / "missing-netns", "does not exist"),
            ("mismatched", regular_namespace, "does not match"),
        ):
            refused = subprocess.run(
                [
                    str(entry),
                    "--config",
                    str(config),
                    "--require-network-namespace",
                    str(namespace),
                ],
                cwd=str(work),
                env=environment,
                capture_output=True,
                text=True,
                timeout=30,
            )
            if refused.returncode == 0:
                print(
                    f"the installed entry accepted a {description} required "
                    f"network namespace\n{refused.stdout}{refused.stderr}",
                    file=sys.stderr,
                )
                return 1
            if (
                "required network namespace" not in refused.stderr
                or expected not in refused.stderr
            ):
                print(
                    f"the installed entry did not report the {description} "
                    f"network namespace\n{refused.stdout}{refused.stderr}",
                    file=sys.stderr,
                )
                return 1
            for marker, what in (
                (runtime_argv, "runtime"),
                (application_argv, "application"),
            ):
                if marker.exists():
                    print(
                        f"the installed entry started the {what} before rejecting "
                        f"the {description} network namespace\n"
                        f"{refused.stdout}{refused.stderr}",
                        file=sys.stderr,
                    )
                    return 1

        # An installed --web simulation launch must refuse an unsupported
        # source before Studio or the simulation launcher is entered. The
        # fixture executables mark their entry; neither may run.
        studio_started = work / "studio-started"
        studio = bin_dir / "irmv_experiment_web"
        studio.write_text(
            "#!/usr/bin/env python3\n"
            "from pathlib import Path\n"
            f"Path({str(studio_started)!r}).write_text('1')\n"
        )
        studio.chmod(0o755)

        # Exercise both process boundaries without real hardware. Supply
        # the configured build capability and an isolated link inventory.
        (work / "instance.json").write_text(
            json.dumps(
                dict(schema_version=1, robot_model="model.json", buses={"can0": {}})
            )
            + "\n"
        )
        config.write_text(
            json.dumps(
                dict(
                    robot_instance="instance.json",
                    dds=dict(interface="lo"),
                    telemetry=dict(recorder=dict(enabled=True, directory="records")),
                )
            )
        )
        for web_args, expected_socket in (
            ([], None),  # Only loopback, the configured CAN bus is missing.
            (["--web"], "/run/irmv-telemetry/live.sock"),
            ([], ""),
        ):
            links = [dict(ifname="lo", link_type="loopback", flags=["UP"])]
            if expected_socket is not None:
                links.append(
                    dict(ifname="can0", link_type="can", linkinfo=dict(info_kind="can"))
                )
            real = subprocess.run(
                [
                    sys.executable,
                    "-c",
                    "import runpy, sys; sys.argv.pop(0); "
                    "sys.path.insert(0, sys.argv[1]); sys.argv.pop(1); "
                    "main = runpy.run_path(sys.argv[0])['main']; "
                    "main.__globals__['REAL_ENABLED'] = True; "
                    f"main.__globals__['namespace_links'] = lambda: {links!r}; "
                    "sys.exit(main())",
                    str(entry),
                    str(bin_dir),
                    "--config",
                    str(config),
                    "--arm-real",
                    "--stop-all",
                    "--require-network-namespace",
                    "/proc/self/ns/net",
                    *web_args,
                ],
                cwd=work,
                env=dict(environment, IRMV_WEB_TELEMETRY_SOCKET="/wrong.sock"),
                capture_output=True,
                text=True,
                timeout=30,
            )
            if expected_socket is None:
                if real.returncode != 1 or "missing ['can0']" not in real.stderr:
                    print("missing CAN interface was not refused", real.stderr)
                    return 1
                continue
            if (
                real.returncode != 7
                or studio_started.exists()
                or "http://" in real.stdout + real.stderr
                or (web_args and "irmv-studio.service" not in real.stdout)
                or runtime_socket.read_text() != expected_socket
                or application_socket.read_text() != expected_socket
            ):
                print(
                    f"unexpected Real Studio behavior ({web_args}):\n"
                    f"{real.stdout}{real.stderr}",
                    file=sys.stderr,
                )
                return 1

        sim_launcher_started = work / "sim-launcher-started"
        sim_launcher = bin_dir / "sim_launch.py"
        sim_launcher.write_text(
            "#!/usr/bin/env python3\n"
            "from pathlib import Path\n"
            "import sys, json\n"
            f"Path({str(sim_launcher_started)!r}).write_text(json.dumps(sys.argv[1:]))\n"
        )
        sim_launcher.chmod(0o755)
        sim_config = work / "sim.json"
        sim_config.write_text(
            json.dumps(
                dict(
                    robot_instance="sim-instance.json",
                    telemetry=dict(recorder=dict(enabled=True, directory="records")),
                )
            )
            + "\n"
        )
        (work / "sim-instance.json").write_text(
            json.dumps(dict(schema_version=1, backend="sim")) + "\n"
        )
        web = subprocess.run(
            [
                str(entry),
                "--config",
                str(sim_config),
                "--web",
                "--locomotion-source",
                "external",
            ],
            cwd=str(work),
            env=environment,
            capture_output=True,
            text=True,
            timeout=30,
        )
        if (
            web.returncode != 2
            or "invalid choice: 'external'" not in web.stderr
            or studio_started.exists()
            or sim_launcher_started.exists()
        ):
            print(
                "the installed --web did not reject the removed external source "
                f"before starting a process\n{web.stdout}{web.stderr}",
                file=sys.stderr,
            )
            return 1
        # Select simulation on the very same physical run, without a namespace.
        profile = work / "profile with spaces.json"
        profile.write_text("{}")
        command = [
            sys.executable,
            "-c",
            "import runpy, sys; sys.argv.pop(0); "
            "sys.path.insert(0, sys.argv[1]); sys.argv.pop(1); "
            "main = runpy.run_path(sys.argv[0])['main']; "
            "main.__globals__['SIMULATION_PYTHON'] = sys.executable; "
            "sys.exit(main())",
            str(entry),
            str(bin_dir),
            "--config",
            str(config),
            "--simulation",
            profile.name,
        ]
        refused = subprocess.run(
            [*command, "--arm-real"],
            cwd=work,
            env=environment,
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert refused.returncode == 1 and "--arm-real" in refused.stderr, (
            refused.stderr
        )
        assert not sim_launcher_started.exists()
        subprocess.run(command, cwd=work, env=environment, check=True, timeout=10)
        forwarded = json.loads(sim_launcher_started.read_text())
        assert forwarded[forwarded.index("--simulation") + 1] == str(profile)
        assert forwarded[forwarded.index("--config") + 1] == str(config)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
