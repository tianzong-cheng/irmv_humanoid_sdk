#!/usr/bin/env python3
"""Installed entry point of the experiment workbench.

Resolves everything from its own prefix: the read-only bridge, the Python
service package and the static workbench assets. It never looks for the source
tree, and it never starts, stops or signals an SDK process.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path


def main(argv: list[str] | None = None) -> int:
    prefix = Path(__file__).resolve().parent.parent
    package_root = prefix / "share" / "irmv" / "experiment-web"
    sys.path.insert(0, str(package_root))
    from experiment_web.run_config import (  # noqa: PLC0415
        RunConfigError,
        resolve_bench_model,
    )
    from experiment_web.server import ExperimentWebServer  # noqa: PLC0415

    parser = argparse.ArgumentParser(prog="irmv_experiment_web")
    parser.add_argument("--records-root", required=True)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument(
        "--reader", default=None, help="defaults to the reader installed in this prefix"
    )
    parser.add_argument(
        "--assets", default=None, help="defaults to the static workbench of this prefix"
    )
    telemetry = parser.add_mutually_exclusive_group()
    telemetry.add_argument(
        "--telemetry-socket", default=None, help="defaults to <data-dir>/live.sock"
    )
    telemetry.add_argument(
        "--robot",
        action="store_true",
        help="receive Real telemetry on the fixed, group-writable host socket",
    )
    parser.add_argument("--simulation", type=Path)
    parser.add_argument(
        "--config",
        default=None,
        help="run configuration; its model declares the Bench URDF and IMU link",
    )
    options = parser.parse_args(argv)

    reader = (
        Path(options.reader) if options.reader else prefix / "bin" / "web_record_query"
    )
    if not reader.is_file():
        print(
            f"irmv_experiment_web: the read-only reader is missing: {reader}",
            file=sys.stderr,
        )
        return 1
    assets = Path(options.assets) if options.assets else package_root / "web"
    if not (assets / "index.html").is_file():
        print(
            f"irmv_experiment_web: the static workbench is missing: {assets}",
            file=sys.stderr,
        )
        return 1
    socket_path = (
        Path("/run/irmv-telemetry/live.sock")
        if options.robot
        else Path(options.telemetry_socket or Path(options.data_dir) / "live.sock")
    )
    port = options.port if options.port is not None else (8765 if options.robot else 0)
    try:
        bench = (
            resolve_bench_model(Path(options.config), options.simulation)
            if options.config
            else None
        )
    except RunConfigError as error:
        print(f"irmv_experiment_web: {error}", file=sys.stderr)
        return 1
    try:
        server = ExperimentWebServer(
            records_root=Path(options.records_root),
            data_dir=Path(options.data_dir),
            reader=reader,
            assets=assets,
            port=port,
            telemetry_socket=socket_path,
            urdf=bench.urdf if bench else None,
            imu_link=bench.imu_link if bench else None,
            asset_root=bench.asset_root if bench else None,
            group_writable_telemetry=options.robot,
        )
    except (OSError, ValueError) as error:
        print(f"irmv_experiment_web: {error}", file=sys.stderr)
        return 1
    print(server.url, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
