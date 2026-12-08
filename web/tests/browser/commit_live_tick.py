#!/usr/bin/env python3
"""Append one committed version-5 tick to a browser fixture run.

The live handoff browser test uses this to turn a live-only tick into a
committed row with the same (stamp, sequence). It writes the same chunk layout
the recorder writes; it is test fixture tooling only. `--print-next` reads the
run index and emits the next tick, which keeps repeated browser runs safe.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from make_fixtures import _chunk, _parallel_row, _runtime_row


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", required=True)
    parser.add_argument("--stamp", type=int)
    parser.add_argument("--seq", type=int)
    parser.add_argument("--print-next", action="store_true")
    args = parser.parse_args()
    run = Path(args.run)
    index_path = run / "index.json"
    index = json.loads(index_path.read_text(encoding="utf-8"))
    if args.print_next:
        chunks = index.get("chunks") or []
        if not chunks:
            raise SystemExit("the fixture run has no committed chunk")
        latest = max(chunks, key=lambda chunk: int(chunk["last_stamp_us"]))
        # JSON numbers above 2**53 lose precision in JavaScript's JSON.parse;
        # decimal strings keep the exact tick all the way to argv.
        print(
            json.dumps(
                {
                    "stamp": str(int(latest["last_stamp_us"]) + 10_000),
                    "seq": str(int(latest["last_state_seq"]) + 1),
                }
            )
        )
        return 0
    if args.stamp is None or args.seq is None:
        raise SystemExit("--stamp and --seq are required unless --print-next")
    metadata = json.loads((run / "meta.json").read_text(encoding="utf-8"))
    joint_count = int(metadata["joint_count"])
    bindings = metadata.get("parallel_bindings") or []
    row = _runtime_row(0, joint_count, args.stamp)
    row["state_seq"] = args.seq
    if bindings:
        control_space = bindings[0].get("control_space", "direct_motor")
        row["parallel"] = [_parallel_row(0, args.stamp, control_space)]
    name = f"chunk_{len(index.get('chunks', [])):06d}.bin"
    (run / name).write_bytes(_chunk([row], joint_count, len(bindings)))
    index.setdefault("chunks", []).append(
        {
            "file": name,
            "rows": 1,
            "first_stamp_us": args.stamp,
            "last_stamp_us": args.stamp,
            "first_state_seq": args.seq,
            "last_state_seq": args.seq,
        }
    )
    index["rows_recorded"] = int(index.get("rows_recorded", 0)) + 1
    index_path.write_text(json.dumps(index), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
