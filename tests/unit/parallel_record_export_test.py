#!/usr/bin/env python3
"""Export one version-5 paired run through the operator tools.

The run is written here with the published chunk layout so the test does not
need a device or a simulation engine. It then goes through the real
``build/read_record`` and ``tools/record_to_npz.py``: the reader must expose
both sides of the binding per sample and the archive must carry named arrays
instead of silently dropping the extension.
"""

from __future__ import annotations

import json
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

import numpy as np

SOURCE_ROOT = Path(__file__).resolve().parents[2]
# ctest passes the built reader explicitly. A direct run falls back to the
# conventional build directory so the test remains easy to reproduce by hand.
READER = (
    Path(sys.argv[1]).resolve()
    if len(sys.argv) > 1
    else SOURCE_ROOT / "build" / "read_record"
)
NPZ_TOOL = SOURCE_ROOT / "tools" / "record_to_npz.py"
FIXTURE = json.loads(
    (SOURCE_ROOT / "tests/support/parallel_live_query_fixture.json").read_text(
        encoding="utf-8"
    )
)

STAMP_US = 4_000_000_000
STATE_SEQ = 1
JOINTS = list(FIXTURE["actuators"])
BINDING = FIXTURE["binding"]


def _u8(value: bool) -> bytes:
    return struct.pack("<B", 1 if value else 0)


def _axis(
    position_valid: bool,
    position: float,
    velocity_valid: bool,
    velocity: float,
    torque_valid: bool,
    torque: float,
    source: int,
) -> bytes:
    return b"".join(
        (
            _u8(position_valid),
            struct.pack("<d", position),
            _u8(velocity_valid),
            struct.pack("<d", velocity),
            _u8(torque_valid),
            struct.pack("<d", torque),
            struct.pack("<I", source),
        )
    )


def _rotor(
    available: bool, position: float, velocity: float, current: float, stamp: int
) -> bytes:
    return b"".join(
        (
            _u8(available),
            struct.pack("<d", position),
            struct.pack("<d", velocity),
            struct.pack("<d", current),
            struct.pack("<Q", stamp),
        )
    )


def _parallel_extension() -> bytes:
    return b"".join(
        (
            struct.pack("<I", 1),
            _axis(True, 0.21, True, 0.22, True, 0.23, 1),
            _axis(True, -0.31, False, 0.0, True, -0.33, 1),
            _axis(True, 0.41, True, 0.42, True, 0.43, 2),
            _axis(True, -0.51, False, 0.0, True, -0.53, 2),
            _u8(True),
            _u8(True),
            struct.pack("<Q", STAMP_US + 1),
            struct.pack("<Q", STAMP_US + 2),
            struct.pack("<Q", 1),
            _rotor(True, 0.71, 0.72, 0.73, STAMP_US + 3),
            _rotor(False, 0.0, 0.0, 0.0, 0),
        )
    )


def _payload(include_parallel: bool) -> bytes:
    fixed = b"".join(
        (
            struct.pack("<QQIIIQ", STAMP_US, STATE_SEQ, 2, 2, 0, 7),
            bytes([1, 0, 1, 1, 0, 1, 1]),
            bytes([0x5A]) + bytes(15),
            struct.pack(
                "<QQQQQQ",
                3,
                STATE_SEQ,
                STATE_SEQ,
                STAMP_US + 3,
                STATE_SEQ,
                STAMP_US - 100,
            ),
            struct.pack("<9d", 0.11, -0.22, 0.33, 1.1, -2.2, 3.3, 4.4, -5.5, 6.6),
            struct.pack("<Q", STAMP_US + 7),
        )
    )
    columns = (
        (0.1, -0.2),  # q
        (0.01, 0.02),  # dq
        (0.0, 0.0),  # tau_ff
        (50.0, 60.0),  # kp
        (2.0, 3.0),  # kd
        (0.3, 0.4),  # measured_q
        (0.03, 0.04),  # measured_dq
        (0.5, 0.6),  # output_torque
        (0.7, 0.8),  # measured_tau_est
    )
    body = b"".join(struct.pack("<2d", *values) for values in columns)
    validity = bytes([1, 0])
    extension = _parallel_extension() if include_parallel else b""
    return fixed + body + validity + extension


def write_run(directory: Path, version: int = 5) -> None:
    directory.mkdir()
    payload = _payload(version == 5)
    header = (
        b"IRMVCH01"
        + struct.pack("<IIII", version, 2, 1, len(payload))
        + struct.pack("<QQQQ", STAMP_US, STAMP_US, STATE_SEQ, STATE_SEQ)
        + struct.pack("<I", zlib.crc32(payload) & 0xFFFFFFFF)
        + bytes(4)
    )
    header = header[:60] + struct.pack("<I", zlib.crc32(header[:60]) & 0xFFFFFFFF)
    (directory / "chunk_0.bin").write_bytes(header + payload)
    meta = {
        "schema_version": version,
        "config_id": "c" * 64,
        "layout_id": "d" * 64,
        "backend": "real",
        "control_hz": 500.0,
        "sample_hz": 100,
        "joint_count": len(JOINTS),
        "joints": JOINTS,
        "units": {
            "position": "rad",
            "velocity": "rad_s",
            "torque": "Nm",
            "kp": "Nm_per_rad",
            "kd": "Nm_s_per_rad",
            "time": "us",
            "imu_orientation_rpy": "rad",
            "imu_angular_velocity": "rad_s",
            "imu_linear_acceleration": "m_s2",
        },
        "imu": {
            "orientation_rpy": {
                "order": "roll,pitch,yaw",
                "unit": "rad",
                "axis_frame": "unknown",
                "axis_order": "unknown",
            }
        },
    }
    if version == 5:
        meta["parallel_bindings"] = [
            {
                "name": BINDING,
                "actuators": FIXTURE["actuators"],
                "logical_joints": FIXTURE["logical_joints"],
                "control_space": FIXTURE["control_space"],
                "sources": FIXTURE["sources"],
            }
        ]
    (directory / "meta.json").write_text(json.dumps(meta), encoding="utf-8")
    index = {
        "schema_version": version,
        "complete": True,
        "joint_count": len(JOINTS),
        "rows_recorded": 1,
        "chunks": [
            {
                "file": "chunk_0.bin",
                "rows": 1,
                "first_stamp_us": STAMP_US,
                "last_stamp_us": STAMP_US,
                "first_state_seq": STATE_SEQ,
                "last_state_seq": STATE_SEQ,
            }
        ],
        "gaps": [],
        "faults": {
            "complete": True,
            "recorded": 0,
            "written": 0,
            "queue_dropped": 0,
            "generation_dropped": 0,
            "write_failures": 0,
            "losses": [],
        },
    }
    (directory / "index.json").write_text(json.dumps(index), encoding="utf-8")
    (directory / "faults.jsonl").write_text("", encoding="utf-8")


def test_export() -> None:
    assert READER.exists(), f"the reader was not built: {READER}"
    with tempfile.TemporaryDirectory(prefix="irmv-parallel-export-") as temp:
        work = Path(temp)
        run = work / "run"
        write_run(run)
        result = subprocess.run(
            [str(READER), "--run", str(run)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert result.returncode == 0, result.stderr
        documents = [json.loads(line) for line in result.stdout.splitlines()]
        sample = next(d for d in documents if d.get("record_type") == "sample")
        summary = next(d for d in documents if "record_kind" in d)
        assert summary["schema_version"] == 5
        assert summary["parallel_bindings"][0]["name"] == BINDING
        feedback = sample["parallel_feedback"]
        assert len(feedback) == 1
        group = feedback[0]
        assert group["pair_valid"] is True
        assert group["motor_stamps_valid"] is True
        assert group["actuators"][0]["position"] == 0.21
        assert group["actuators"][0]["source"] == "real_measured"
        assert group["actuators"][1]["velocity_valid"] is False
        assert group["actuators"][1].get("velocity") is None
        assert group["logical_joints"][0]["feedback_torque"] == 0.43
        assert group["logical_joints"][0]["source"] == "shared_solver_derived"
        assert group["rotor"][0]["available"] is True
        assert group["rotor"][1]["available"] is False

        archive_path = work / "run.npz"
        convert = subprocess.run(
            [
                sys.executable,
                str(NPZ_TOOL),
                str(run),
                str(archive_path),
                "--reader",
                str(READER),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        assert convert.returncode == 0, convert.stderr
        archive = np.load(archive_path, allow_pickle=False)
        assert int(archive["schema_version"]) == 5
        assert list(archive["parallel_binding_names"]) == [BINDING]
        assert list(archive["parallel_actuator_names"][0]) == FIXTURE["actuators"]
        assert (
            list(archive["parallel_logical_joint_names"][0])
            == FIXTURE["logical_joints"]
        )
        assert archive["parallel_actuator_position"].shape == (1, 1, 2)
        assert archive["parallel_actuator_position"][0, 0, 0] == 0.21
        assert archive["parallel_actuator_velocity_valid"][0, 0, 1] == np.bool_(False)
        assert np.isnan(archive["parallel_actuator_velocity"][0, 0, 1])
        assert archive["parallel_logical_joint_feedback_torque"][0, 0, 0] == 0.43
        assert archive["parallel_pair_valid"][0, 0] == np.bool_(True)
        assert archive["parallel_rotor_available"][0, 0, 0] == np.bool_(True)
        assert archive["parallel_rotor_available"][0, 0, 1] == np.bool_(False)


def test_v4_export_unchanged() -> None:
    assert READER.exists(), f"the reader was not built: {READER}"
    with tempfile.TemporaryDirectory(prefix="irmv-v4-export-") as temp:
        work = Path(temp)
        run = work / "run"
        write_run(run, version=4)
        result = subprocess.run(
            [str(READER), "--run", str(run)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert result.returncode == 0, result.stderr
        documents = [json.loads(line) for line in result.stdout.splitlines()]
        sample = next(d for d in documents if d.get("record_type") == "sample")
        summary = next(d for d in documents if "record_kind" in d)
        assert summary["schema_version"] == 4
        assert "parallel_bindings" not in summary
        assert "parallel_feedback" not in sample

        archive_path = work / "run.npz"
        convert = subprocess.run(
            [
                sys.executable,
                str(NPZ_TOOL),
                str(run),
                str(archive_path),
                "--reader",
                str(READER),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        assert convert.returncode == 0, convert.stderr
        archive = np.load(archive_path, allow_pickle=False)
        assert int(archive["schema_version"]) == 4
        assert not any(name.startswith("parallel_") for name in archive.files)


if __name__ == "__main__":
    test_export()
    test_v4_export_unchanged()
    print("parallel_record_export_test: OK")
