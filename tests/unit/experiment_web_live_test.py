#!/usr/bin/env python3
"""Bounded live tails, deduplication and committed-record reconciliation.

The store is fed with envelopes the recorder writes. No wall-clock sleep and no
socket are needed: the tests pass a frozen arrival time where time matters and
assert on keys, coverage and revisions directly.
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

SOURCE_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SOURCE_ROOT))

from tools.experiment_web.live_store import (  # noqa: E402
    LiveError,
    LiveStore,
    run_id_for_directory,
)

PARALLEL_FIXTURE = json.loads(
    (SOURCE_ROOT / "tests/support/parallel_live_query_fixture.json").read_text(
        encoding="utf-8"
    )
)
PARALLEL_BINDING = PARALLEL_FIXTURE["binding"]
PARALLEL_ACTUATORS = PARALLEL_FIXTURE["actuators"]
PARALLEL_LOGICAL_JOINTS = PARALLEL_FIXTURE["logical_joints"]


def _escape_parallel_segment(value: str) -> str:
    from urllib.parse import quote

    return quote(value, safe="_.-")


def parallel_signal(side: str, axis: str, field: str) -> str:
    return (
        f"parallel/{_escape_parallel_segment(PARALLEL_BINDING)}/{side}/"
        f"{_escape_parallel_segment(axis)}/{field}"
    )


PARALLEL_ACTUATOR_POSITION = parallel_signal(
    "actuator", PARALLEL_ACTUATORS[0], "position"
)
PARALLEL_LOGICAL_POSITION = parallel_signal(
    "logical_joint", PARALLEL_LOGICAL_JOINTS[0], "position"
)
PARALLEL_LOGICAL_VELOCITY = parallel_signal(
    "logical_joint", PARALLEL_LOGICAL_JOINTS[1], "velocity"
)
PARALLEL_ROTOR_POSITION = (
    f"parallel/{_escape_parallel_segment(PARALLEL_BINDING)}/rotor/"
    f"{_escape_parallel_segment(PARALLEL_ACTUATORS[0])}/position_rad"
)


def runtime_run(root: Path, name: str, boot_id: str = "boot-live") -> Path:
    directory = root / name
    directory.mkdir()
    (directory / "meta.json").write_text(
        json.dumps(
            {
                "schema_version": 4,
                "config_id": "a" * 64,
                "layout_id": "b" * 64,
                "sample_hz": 100,
                "joint_count": 2,
                "joints": ["j1", "j2"],
                "clock": {
                    "clock": "linux_clock_monotonic",
                    "boot_id": boot_id,
                    "available": True,
                },
            }
        ),
        encoding="utf-8",
    )
    return directory


def parallel_runtime_run(root: Path, name: str) -> Path:
    directory = root / name
    directory.mkdir()
    (directory / "meta.json").write_text(
        json.dumps(
            {
                "schema_version": 5,
                "config_id": "c" * 64,
                "layout_id": "d" * 64,
                "sample_hz": 100,
                "joint_count": len(PARALLEL_ACTUATORS),
                "joints": PARALLEL_ACTUATORS,
                "clock": {
                    "clock": "linux_clock_monotonic",
                    "boot_id": "boot-live",
                    "available": True,
                },
                "parallel_bindings": [
                    {
                        "name": PARALLEL_BINDING,
                        "actuators": PARALLEL_ACTUATORS,
                        "logical_joints": PARALLEL_LOGICAL_JOINTS,
                        "control_space": PARALLEL_FIXTURE["control_space"],
                        "sources": PARALLEL_FIXTURE["sources"],
                    }
                ],
            }
        ),
        encoding="utf-8",
    )
    return directory


def parallel_runtime_sample(stamp: int, seq: int, position: float = 0.21) -> dict:
    sample = runtime_sample(stamp, seq)
    sample["parallel_feedback"] = [
        {
            "binding_index": 0,
            "pair_valid": True,
            "motor_stamps_valid": True,
            "motor_skew_us": "1",
            "motor_rx_stamp_us": [str(stamp + 1), str(stamp + 2)],
            "actuators": [
                {
                    "position": position,
                    "position_valid": True,
                    "velocity": 0.22,
                    "velocity_valid": True,
                    "feedback_torque": 0.23,
                    "feedback_torque_valid": True,
                    "source": "real_measured",
                },
                {
                    "position": -0.31,
                    "position_valid": True,
                    "velocity_valid": False,
                    "feedback_torque": -0.33,
                    "feedback_torque_valid": True,
                    "source": "real_measured",
                },
            ],
            "logical_joints": [
                {
                    "position": 0.41,
                    "position_valid": True,
                    "velocity": 0.42,
                    "velocity_valid": True,
                    "feedback_torque": 0.43,
                    "feedback_torque_valid": True,
                    "source": "shared_solver_derived",
                },
                {
                    "position": -0.51,
                    "position_valid": True,
                    "velocity_valid": False,
                    "feedback_torque": -0.53,
                    "feedback_torque_valid": True,
                    "source": "shared_solver_derived",
                },
            ],
            "rotor": [
                {
                    "available": True,
                    "position_rad": 0.71,
                    "velocity_rad_s": 0.72,
                    "current_a": 0.73,
                    "rx_stamp_us": str(stamp + 3),
                },
                {"available": False},
            ],
        }
    ]
    return sample


def application_run(root: Path, name: str) -> Path:
    directory = root / name
    directory.mkdir()
    (directory / "meta.json").write_text(
        json.dumps(
            {
                "schema": "irmv.application_velocity",
                "version": 1,
                "config_id": "a" * 64,
                "layout_id": "b" * 64,
                "sample_hz": 100,
                "clock": {
                    "clock": "linux_clock_monotonic",
                    "boot_id": "boot-live",
                    "available": True,
                },
            }
        ),
        encoding="utf-8",
    )
    return directory


def envelope(
    run_path: Path,
    source: str,
    transport_seq: int,
    kind: str,
    payload: dict,
    emitter: str = "e" * 32,
) -> dict:
    return {
        "version": 1,
        "emitter_id": emitter,
        "run_path": str(run_path),
        "source": source,
        "transport_seq": str(transport_seq),
        "kind": kind,
        "payload": payload,
    }


def runtime_sample(stamp: int, seq: int, q0: float = 0.5) -> dict:
    return {
        "kind": "sample",
        "stamp_us": str(stamp),
        "state_seq": str(seq),
        "joint_count": 2,
        "command_present": True,
        "feedback_valid": True,
        "output_valid": True,
        "imu_valid": True,
        "q": [q0, 0.0],
        "dq": [0.0, 0.0],
        "tau_ff": [0.0, 0.0],
        "kp": [1.0, 1.0],
        "kd": [0.1, 0.1],
        "measured_q": [q0, 0.0],
        "measured_dq": [0.0, 0.0],
        "measured_tau_est": [0.0, 0.0],
        "output_torque": [0.0, 0.0],
        "joint_valid": [True, True],
        "imu_orientation_rpy": [0.0, 0.0, 0.0],
        "imu_angular_velocity": [0.0, 0.0, 0.0],
        "imu_linear_acceleration": [0.0, 0.0, 0.0],
    }


def application_sample(stamp: int, seq: int, forward: float = 0.1) -> dict:
    return {
        "kind": "sample",
        "stamp_us": str(stamp),
        "sample_seq": str(seq),
        "identity_known": True,
        "runtime_id": "1" * 32,
        "session_id": "2" * 32,
        "latest_state_seq": str(seq),
        "forward": forward,
        "lateral": -0.2,
        "yaw": 0.3,
    }


class LiveStoreTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.store = LiveStore(self.root)

    def tearDown(self) -> None:
        self.temp.cleanup()

    def test_catalog_status_distinguishes_recent_stale_and_complete(self) -> None:
        run = runtime_run(self.root, "run_status")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}), now_ms=1000)
        self.assertEqual(
            self.store.CatalogStatus(now_ms=1500)[run_id],
            {"active": True, "age_ms": 500},
        )
        self.assertFalse(self.store.CatalogStatus(now_ms=5001)[run_id]["active"])
        self.store.ingest(
            envelope(run, "runtime", 2, "status", {"complete": True}), now_ms=6000
        )
        self.assertFalse(self.store.CatalogStatus(now_ms=6001)[run_id]["active"])

    def test_unchanged_snapshot_reports_stale_stream(self) -> None:
        now = [1.0]
        store = LiveStore(self.root, clock=lambda: now[0])
        run = runtime_run(self.root, "run_stale")
        run_id = run_id_for_directory(self.root, run)
        store.ingest(envelope(run, "runtime", 1, "hello", {}))
        snapshot = store.Snapshot(run_id, [], 0, 5000)
        self.assertTrue(snapshot.get("active"))
        now[0] = 5.0
        stale = store.Snapshot(
            run_id, [], 0, 5000, after_revision=int(snapshot["revision"])
        )
        self.assertFalse(stale["changed"])
        self.assertFalse(stale["active"])

    def test_late_join_has_hello_and_the_start_of_the_tail(self) -> None:
        run = runtime_run(self.root, "run_1")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(run, "runtime", 2, "sample", runtime_sample(1000, 1))
        )
        snapshot = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 5000, 10)
        self.assertTrue(snapshot["ok"])
        self.assertTrue(snapshot["changed"])
        self.assertEqual(snapshot["coverage"]["begin_us"], "1000")
        points = snapshot["series"][0]["points"]
        self.assertEqual(points[0]["t"], "1000")
        self.assertEqual(points[0]["v"], 0.5)
        self.assertEqual(snapshot["identity"]["run_path"], str(run))

    def test_two_arrival_orders_produce_the_same_tail(self) -> None:
        run_a = runtime_run(self.root, "run_a")
        run_b = runtime_run(self.root, "run_b")
        store_b = LiveStore(self.root)
        self.store.ingest(envelope(run_a, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(run_a, "runtime", 2, "sample", runtime_sample(1000, 1, 0.1))
        )
        self.store.ingest(
            envelope(run_a, "runtime", 3, "sample", runtime_sample(2000, 2, 0.2))
        )
        store_b.ingest(envelope(run_b, "runtime", 1, "hello", {}))
        store_b.ingest(
            envelope(run_b, "runtime", 2, "sample", runtime_sample(2000, 2, 0.2))
        )
        store_b.ingest(
            envelope(run_b, "runtime", 3, "sample", runtime_sample(1000, 1, 0.1))
        )
        a = self.store.Snapshot(
            run_id_for_directory(self.root, run_a), ["runtime/j1/q"], 0, 5000, 10
        )
        b = store_b.Snapshot(
            run_id_for_directory(self.root, run_b), ["runtime/j1/q"], 0, 5000, 10
        )
        self.assertEqual(
            [(p["t"], p["v"]) for p in a["series"][0]["points"]],
            [(p["t"], p["v"]) for p in b["series"][0]["points"]],
        )

    def test_same_sample_is_counted_once(self) -> None:
        run = runtime_run(self.root, "run_dup")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        sample = envelope(run, "runtime", 2, "sample", runtime_sample(1000, 1))
        self.store.ingest(sample)
        revision = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 5000, 10)[
            "revision"
        ]
        self.store.ingest(sample)
        snapshot = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 5000, 10)
        self.assertEqual(snapshot["revision"], revision)
        keys = {(p["t"], p["seq"]) for p in snapshot["series"][0]["points"]}
        self.assertEqual(len(keys), len(snapshot["series"][0]["points"]))

    def test_partial_real_measurements(self) -> None:
        run = runtime_run(self.root, "run_partial")
        meta = run / "meta.json"
        meta.write_text(json.dumps({**json.loads(meta.read_text()), "backend": "real"}))
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        for seq, state in enumerate((0, 4, 3), 1):
            sample = runtime_sample(seq * 1000, seq)
            sample.update(
                execution_state=state,
                feedback_valid=False,
                joint_valid=[True, False],
                command_present=False,
            )
            self.store.ingest(envelope(run, "runtime", seq + 1, "sample", sample))
        for field in ("measured_q", "measured_dq", "measured_tau_est"):
            ids = [f"runtime/j1/{field}", f"runtime/j2/{field}", "runtime/j1/q"]
            series = self.store.Snapshot(run_id, ids, 0, 5000, 100)["series"]
            self.assertEqual(
                [p["valid"] for p in series[0]["points"]], [True, True, False]
            )
            for row in series[1:]:
                self.assertFalse(any(p["valid"] for p in row["points"]))

    def test_transport_loss_and_out_of_order_samples_do_not_stitch(self) -> None:
        run = runtime_run(self.root, "run_loss")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(run, "runtime", 3, "sample", runtime_sample(2000, 2, 0.2))
        )
        self.store.ingest(
            envelope(run, "runtime", 2, "sample", runtime_sample(1000, 1, 0.1))
        )
        snapshot = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 5000, 10)
        self.assertEqual(snapshot["transport_losses"], 1)
        stamps = [int(point["t"]) for point in snapshot["series"][0]["points"]]
        self.assertEqual(stamps, sorted(stamps))

    def test_committed_sample_replaces_the_temporary_copy(self) -> None:
        run = runtime_run(self.root, "run_merge")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(run, "runtime", 2, "sample", runtime_sample(1000, 1, 0.1))
        )
        self.store.ingest(
            envelope(run, "runtime", 3, "sample", runtime_sample(3000, 3, 0.3))
        )
        reply = {
            "ok": True,
            "series": [
                {
                    "signal": {"id": "runtime/j1/q"},
                    "points": [
                        {
                            "t": "1000",
                            "seq": "1",
                            "v": 0.1,
                            "valid": True,
                            "segment": 0,
                            "agg": "first",
                        }
                    ],
                }
            ],
            "committed": {"begin_us": "1000", "end_us": "2001", "complete": False},
        }
        merged = self.store.merge_range(reply, run_id, ["runtime/j1/q"], 0, 5000, 10)
        points = merged["series"][0]["points"]
        keys = [(point["t"], point["seq"]) for point in points]
        self.assertEqual(len(keys), len(set(keys)))
        self.assertEqual([point["t"] for point in points], ["1000", "3000"])
        self.assertTrue(merged["live"]["active"])

    def test_application_source_mismatch_is_refused(self) -> None:
        run = runtime_run(self.root, "run_wrong_source")
        with self.assertRaises(LiveError):
            self.store.ingest(envelope(run, "application", 1, "hello", {}))

    def test_two_runtime_restarts_are_separate_runs(self) -> None:
        first = runtime_run(self.root, "run_boot_a", "boot-a")
        second = runtime_run(self.root, "run_boot_b", "boot-b")
        first_id = run_id_for_directory(self.root, first)
        second_id = run_id_for_directory(self.root, second)
        self.store.ingest(envelope(first, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(first, "runtime", 2, "sample", runtime_sample(1000, 1))
        )
        self.store.ingest(
            envelope(second, "runtime", 1, "hello", {}),
            now_ms=1.0,
        )
        self.store.ingest(
            envelope(second, "runtime", 2, "sample", runtime_sample(9000, 1)),
            now_ms=2.0,
        )
        first_snapshot = self.store.Snapshot(first_id, ["runtime/j1/q"], 0, 10000, 10)
        second_snapshot = self.store.Snapshot(second_id, ["runtime/j1/q"], 0, 10000, 10)
        self.assertEqual(first_snapshot["coverage"]["begin_us"], "1000")
        self.assertEqual(second_snapshot["coverage"]["begin_us"], "9000")
        self.assertNotEqual(
            first_snapshot["identity"]["run_path"],
            second_snapshot["identity"]["run_path"],
        )

    def test_more_than_eight_live_runs_are_refused(self) -> None:
        for index in range(8):
            run = runtime_run(self.root, f"run_{index}")
            self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
            self.store.ingest(
                envelope(run, "runtime", 2, "sample", runtime_sample(1000, 1))
            )
        ninth = runtime_run(self.root, "run_ninth")
        with self.assertRaises(LiveError):
            self.store.ingest(envelope(ninth, "runtime", 1, "hello", {}))
        self.assertEqual(len(self.store.active_runs()), 8)

    def test_tail_is_bounded_in_time_and_names_its_eviction(self) -> None:
        run = runtime_run(self.root, "run_long")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        sequence = 1
        for index in range(20):
            stamp = index * 1_000_000
            self.store.ingest(
                envelope(
                    run,
                    "runtime",
                    sequence + 1,
                    "sample",
                    runtime_sample(stamp, sequence),
                ),
                now_ms=float(index),
            )
            sequence += 1
        snapshot = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 20_000_000, 100)
        self.assertIsNotNone(snapshot["coverage"]["evicted_before_us"])
        self.assertGreater(int(snapshot["coverage"]["evicted_before_us"]), 0)
        self.assertLessEqual(len(snapshot["series"][0]["points"]), 400)

    def test_after_revision_returns_an_empty_change(self) -> None:
        run = runtime_run(self.root, "run_rev")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        snapshot = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 5000, 10)
        same = self.store.Snapshot(
            run_id,
            ["runtime/j1/q"],
            0,
            5000,
            10,
            after_revision=int(snapshot["revision"]),
        )
        self.assertFalse(same["changed"])

    def test_application_values_come_from_their_own_run(self) -> None:
        run = application_run(self.root, "app_run")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "application", 1, "hello", {}))
        self.store.ingest(
            envelope(run, "application", 2, "sample", application_sample(1000, 0, 0.4))
        )
        snapshot = self.store.Snapshot(run_id, ["application//forward"], 0, 5000, 10)
        self.assertEqual(snapshot["series"][0]["points"][0]["v"], 0.4)

    def test_live_gap_starts_a_new_segment_and_never_joins_commit(self) -> None:
        run = runtime_run(self.root, "run_gap")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(run, "runtime", 2, "sample", runtime_sample(1000, 1))
        )
        self.store.ingest(
            envelope(run, "runtime", 3, "sample", runtime_sample(30000, 2))
        )
        snapshot = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 40000, 100)
        segments = [point["segment"] for point in snapshot["series"][0]["points"]]
        self.assertGreater(segments[-1], segments[0])
        reply = {
            "ok": True,
            "series": [
                {
                    "signal": {"id": "runtime/j1/q"},
                    "points": [
                        {
                            "t": "1000",
                            "seq": "1",
                            "v": 0.1,
                            "valid": True,
                            "segment": 0,
                            "agg": "first",
                        }
                    ],
                }
            ],
            "committed": {"begin_us": "1000", "end_us": "1001", "complete": False},
        }
        merged = self.store.merge_range(reply, run_id, ["runtime/j1/q"], 0, 40000, 100)
        points = merged["series"][0]["points"]
        self.assertEqual(points[0]["segment"], 0)
        self.assertGreater(points[1]["segment"], 0)

    def test_faults_and_rejections_are_bounded(self) -> None:
        run = runtime_run(self.root, "run_fault_bound")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        for seq in range(2000):
            self.store.ingest(
                envelope(
                    run,
                    "runtime",
                    seq + 2,
                    "fault",
                    {"record_seq": str(seq), "detected_stamp_us": str(seq)},
                )
            )
        snapshot = self.store.Snapshot(run_id, ["runtime/j1/q"], 0, 5000, 10)
        self.assertLessEqual(len(snapshot["faults"]), 1024)
        for index in range(100):
            extra = runtime_run(self.root, f"run_reject_{index}")
            try:
                self.store.ingest(envelope(extra, "runtime", 1, "hello", {}))
            except LiveError:
                pass
        self.assertLessEqual(len(self.store._rejected), 32)

    def test_parallel_signals_use_both_sides_of_one_sample(self) -> None:
        run = parallel_runtime_run(self.root, "run_parallel")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(
                run,
                "runtime",
                2,
                "sample",
                parallel_runtime_sample(1000, 1, 0.21),
            )
        )
        actuator = PARALLEL_ACTUATOR_POSITION
        logical = PARALLEL_LOGICAL_POSITION
        invalid = PARALLEL_LOGICAL_VELOCITY
        rotor = PARALLEL_ROTOR_POSITION
        snapshot = self.store.Snapshot(
            run_id, [actuator, logical, invalid, rotor], 0, 5000
        )
        self.assertTrue(snapshot["ok"])
        points = {item["signal_id"]: item["points"] for item in snapshot["series"]}
        self.assertEqual(points[actuator][0]["v"], 0.21)
        self.assertTrue(points[actuator][0]["valid"])
        self.assertEqual(points[actuator][0]["seq"], "1")
        self.assertEqual(points[actuator][0]["source"], "real_measured")
        self.assertEqual(points[logical][0]["v"], 0.41)
        self.assertEqual(points[logical][0]["source"], "shared_solver_derived")
        self.assertFalse(points[invalid][0]["valid"])
        self.assertIsNone(points[invalid][0]["v"])
        # Rotor details are committed history only; a live subscription does
        # not fail and publishes no tail points.
        self.assertEqual(points[rotor], [])
        identity = snapshot["identity"]
        self.assertEqual(identity["schema_version"], 5)
        self.assertEqual(identity["parallel_bindings"][0]["name"], PARALLEL_BINDING)

    def test_parallel_live_commit_joins_one_identity_only(self) -> None:
        run = parallel_runtime_run(self.root, "run_parallel_merge")
        run_id = run_id_for_directory(self.root, run)
        signal_id = PARALLEL_ACTUATOR_POSITION
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(run, "runtime", 2, "sample", parallel_runtime_sample(1000, 1))
        )
        reply = {
            "ok": True,
            "context": {"run_id": run_id},
            "series": [
                {
                    "signal": {"id": signal_id},
                    "points": [
                        {
                            "t": "1000",
                            "seq": "1",
                            "v": 0.99,
                            "valid": True,
                            "segment": 0,
                            "agg": "first",
                        }
                    ],
                }
            ],
            "committed": {"begin_us": "1000", "end_us": "1001", "complete": False},
        }
        merged = self.store.merge_range(reply, run_id, [signal_id], 0, 5000, 100)
        points = merged["series"][0]["points"]
        self.assertEqual(len(points), 1)
        self.assertEqual(points[0]["v"], 0.99)

        other = {
            "ok": True,
            "context": {"run_id": "another-run"},
            "series": [{"signal": {"id": signal_id}, "points": []}],
            "committed": {"begin_us": "1000", "end_us": "1001", "complete": False},
        }
        refused = self.store.merge_range(other, run_id, [signal_id], 0, 5000, 100)
        self.assertEqual(refused["series"][0]["points"], [])
        self.assertNotIn("live", refused)

    def test_faults_are_merged_once(self) -> None:
        run = runtime_run(self.root, "run_fault")
        run_id = run_id_for_directory(self.root, run)
        self.store.ingest(envelope(run, "runtime", 1, "hello", {}))
        self.store.ingest(
            envelope(
                run,
                "runtime",
                2,
                "fault",
                {"record_seq": "4", "detected_stamp_us": "1000"},
            )
        )
        reply = {"ok": True, "events": [{"event_id": "4"}]}
        merged = self.store.merge_events(reply, run_id)
        self.assertEqual(len(merged["events"]), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
