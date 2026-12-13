"""Command-line entry point of the local experiment workbench service."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .catalog import CatalogError, canonical_records_root
from .run_config import RunConfigError, resolve_bench_model
from .server import ExperimentWebServer


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="experiment_web")
    parser.add_argument("--records-root", required=True)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--reader", required=True)
    parser.add_argument(
        "--assets", default=str(Path(__file__).resolve().parents[2] / "web")
    )
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--telemetry-socket", default=None)
    parser.add_argument("--simulation", type=Path)
    parser.add_argument(
        "--config",
        default=None,
        help="run configuration; its model declares the Bench URDF and IMU link",
    )
    args = parser.parse_args(argv)

    try:
        records_root = canonical_records_root(args.records_root)
    except CatalogError as error:
        print(f"experiment_web: {error}", file=sys.stderr)
        return 1
    reader = Path(args.reader)
    if not reader.is_file():
        print(f"experiment_web: the reader does not exist: {reader}", file=sys.stderr)
        return 1

    try:
        bench = (
            resolve_bench_model(Path(args.config), args.simulation)
            if args.config
            else None
        )
    except RunConfigError as error:
        print(f"experiment_web: {error}", file=sys.stderr)
        return 1

    try:
        server = ExperimentWebServer(
            records_root=records_root,
            data_dir=Path(args.data_dir),
            reader=reader,
            assets=Path(args.assets),
            port=args.port,
            telemetry_socket=Path(args.telemetry_socket)
            if args.telemetry_socket
            else None,
            urdf=bench.urdf if bench else None,
            imu_link=bench.imu_link if bench else None,
            asset_root=bench.asset_root if bench else None,
        )
    except (OSError, ValueError) as error:
        print(f"experiment_web: {error}", file=sys.stderr)
        return 1
    print(server.url, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
