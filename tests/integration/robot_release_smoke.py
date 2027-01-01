"""Check installed robot CLI errors, launcher help and Fake runtime shutdown."""

import argparse
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix", type=Path)
    prefix = parser.parse_args().prefix.resolve()
    environment = dict(os.environ)
    environment.pop("PYTHONPATH", None)
    environment.pop("PYTHONHOME", None)
    with tempfile.TemporaryDirectory() as run:

        def check_cli(binary, args, code, *messages):
            result = subprocess.run(
                [prefix / "bin" / binary, *args],
                cwd=run,
                env=environment,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT if code else None,
                text=True,
                timeout=30,
            )
            if result.returncode != code or not all(
                msg in result.stdout for msg in messages
            ):
                raise SystemExit(
                    f"{binary} {args} exited {result.returncode}, expected {code} and {messages}:\n{result.stdout}"
                )

        check_cli("robot_runtime", [], 2, "usage: robot_runtime")
        check_cli(
            "robot_runtime",
            ["--config", prefix / "etc/irmv/missing-run.json"],
            1,
            "configuration error",
        )
        check_cli(
            "irmv_maintenance", [], 2, "usage: irmv_maintenance", "--isolated-bench"
        )
        check_cli("irmv-sdk", ["--help"], 0, "--locomotion-source", "--stop-all")

        log = Path(run) / "runtime.log"
        with log.open("w", encoding="utf-8") as stream:
            process = subprocess.Popen(
                [
                    str(prefix / "bin/robot_runtime"),
                    "--config",
                    str(prefix / "etc/irmv/fake/run.json"),
                    "--domain",
                    "97",
                ],
                cwd=run,
                env=environment,
                stdin=subprocess.DEVNULL,
                stdout=stream,
                stderr=subprocess.STDOUT,
            )
        try:
            deadline = time.monotonic() + 30
            booted = False
            while time.monotonic() < deadline:
                output = log.read_text(encoding="utf-8", errors="replace")
                if "BootCompleted" in output and 'from="Boot"' in output:
                    booted = True
                    break
                if process.poll() is not None:
                    break
                time.sleep(0.1)
            if not booted:
                raise SystemExit(
                    "the installed Fake runtime did not boot:\n"
                    + log.read_text(encoding="utf-8", errors="replace")[-4000:]
                )
            process.send_signal(signal.SIGTERM)
            process.wait(timeout=30)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
        output = log.read_text(encoding="utf-8", errors="replace")
        if process.returncode != 0:
            raise SystemExit(
                f"the installed Fake runtime exited {process.returncode}:\n"
                + output[-4000:]
            )
        if "clean shutdown" not in output:
            raise SystemExit(
                "the installed Fake runtime did not report a clean shutdown:\n"
                + output[-4000:]
            )
        print("the installed Fake deployment started and stopped cleanly")


if __name__ == "__main__":
    main()
