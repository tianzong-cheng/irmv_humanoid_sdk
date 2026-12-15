#!/usr/bin/env python3
"""Install or update a Real or Sim IRMV SDK deployment.

Examples:
  python3 tools/install_sdk.py real --config-dir /path/to/config
  python3 tools/install_sdk.py sim --config-dir /path/to/config
  python3 tools/install_sdk.py real --check-only --dry-run
  python3 tools/install_sdk.py real --rollback

The installer builds, stages a version directory, preserves operator
configuration and switches the stable prefix symlink. It never arms Real
motion.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from irmv_deploy import flows
from irmv_deploy.layout import LayoutError
from irmv_deploy.runner import CommandError


def _common(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--source",
        default=str(Path(__file__).resolve().parents[1]),
        help="SDK source checkout (default: the checkout containing this script)",
    )
    parser.add_argument("--prefix", help="stable install prefix")
    parser.add_argument("--versions-dir", help="version directory parent")
    parser.add_argument("--build-dir", help="build tree (default: build/<preset>)")
    parser.add_argument(
        "--fresh",
        action="store_true",
        help="discard the CMake cache and configure from scratch",
    )
    parser.add_argument("--config-dir", help="deployment files to copy")
    parser.add_argument(
        "--link",
        metavar="PATH",
        help="create the irmv command symlink at PATH (default: ~/.local/bin/irmv)",
    )
    parser.add_argument(
        "--no-link",
        action="store_true",
        help="do not create the irmv command symlink",
    )
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    parser.add_argument("--keep", type=int, default=2)
    parser.add_argument(
        "--skip-tests",
        action="store_true",
        help="skip the core CTest label after building",
    )
    parser.add_argument(
        "--adopt",
        action="store_true",
        help="move a legacy directory prefix into the version directory",
    )
    parser.add_argument(
        "--skip-submodules",
        action="store_true",
        help="use the existing submodule checkouts and only verify their pins",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="replace an existing version directory with the same build id",
    )
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("--rollback", action="store_true")
    parser.add_argument("--verbose", action="store_true")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Install or update the Real or Sim IRMV SDK",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    subparsers = parser.add_subparsers(dest="mode", required=True)

    real = subparsers.add_parser("real", help="Real CAN-FD/IMU deployment")
    _common(real)
    real.add_argument("--service-user")
    real.add_argument("--service-group")
    real.add_argument("--device-group")
    real.add_argument("--can-usb-id")
    real.add_argument("--imu-usb-id")
    real.add_argument(
        "--allow-dirty",
        action="store_true",
        help="development only: build a tracked-modified source tree",
    )
    real.add_argument(
        "--migrate-user",
        action="store_true",
        help="change ownership of /var/lib/irmv to the selected service user",
    )
    real.add_argument(
        "--no-boot-namespace",
        action="store_true",
        help="do not install the oneshot unit that recreates /run/netns/irmv-dds",
    )

    sim = subparsers.add_parser("sim", help="Simulation deployment")
    _common(sim)
    sim.add_argument("--sim-python", help="existing simulation interpreter")
    sim.add_argument("--venv", help="simulation virtual environment path")
    sim.add_argument(
        "--skip-sim-deps",
        action="store_true",
        help="do not create the venv or install simulation requirements",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.prefix is None:
        args.prefix = (
            "/opt/irmv" if args.mode == "real" else str(Path.home() / ".local/irmv-sim")
        )
    if args.jobs < 1:
        parser.error("--jobs must be at least 1")
    try:
        if args.mode == "real":
            return flows.run_real(args)
        return flows.run_sim(args)
    except (LayoutError, CommandError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
