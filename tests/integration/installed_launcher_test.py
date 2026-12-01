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
        for option in ("--locomotion-source", "--stop-all"):
            if option not in help_run.stdout:
                print(
                    f"the installed entry does not expose {option}\n" + help_run.stdout,
                    file=sys.stderr,
                )
                return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
