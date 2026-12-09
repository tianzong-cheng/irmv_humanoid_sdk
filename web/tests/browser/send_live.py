#!/usr/bin/env python3
"""Send one hello and a few live runtime samples to the service's datagram."""

from __future__ import annotations

import argparse
import json
import math
import socket
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--socket", required=True)
    parser.add_argument("--run", required=True)
    parser.add_argument("--start", type=int, default=9007199270000000)
    parser.add_argument("--count", type=int, default=8)
    parser.add_argument("--value", type=float, default=0.9)
    parser.add_argument("--seq", type=int, default=5000)
    parser.add_argument("--fault", action="store_true")
    parser.add_argument(
        "--parallel",
        action="store_true",
        help="send both sides of every binding declared by the run metadata",
    )
    args = parser.parse_args()
    client = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    emitter = "e" * 32
    metadata = {}
    if args.parallel:
        metadata = json.loads(
            (Path(args.run) / "meta.json").read_text(encoding="utf-8")
        )
        if metadata.get("schema_version") != 5:
            raise SystemExit("--parallel requires a version-5 run")

    def parallel_feedback(index: int, value: float) -> list[dict]:
        feedback = []
        for binding_index, binding in enumerate(
            metadata.get("parallel_bindings") or []
        ):
            sources = binding.get("sources") or {}

            def axis(
                position: float,
                velocity: float,
                torque: float,
                source: str,
                valid: bool = True,
            ) -> dict:
                return {
                    "position": position,
                    "position_valid": True,
                    "velocity": velocity,
                    "velocity_valid": valid,
                    "feedback_torque": torque,
                    "feedback_torque_valid": True,
                    "source": source,
                }

            actuator_sources = sources.get("actuators") or []
            logical_sources = sources.get("logical_joints") or []
            feedback.append(
                {
                    "binding_index": binding_index,
                    "pair_valid": True,
                    "motor_stamps_valid": True,
                    "motor_rx_stamp_us": [
                        str(args.start + index * 10_000 + 1),
                        str(args.start + index * 10_000 + 2),
                    ],
                    "motor_skew_us": "1",
                    "actuators": [
                        axis(
                            value + 0.01 * j,
                            0.22,
                            0.23,
                            actuator_sources[j]
                            if j < len(actuator_sources)
                            else "real_measured",
                        )
                        for j in range(2)
                    ],
                    "logical_joints": [
                        axis(
                            value + 0.2 + 0.01 * j,
                            0.42,
                            0.43,
                            logical_sources[j]
                            if j < len(logical_sources)
                            else "shared_solver_derived",
                            valid=not (index < 2 and j == 1),
                        )
                        for j in range(2)
                    ],
                    "rotor": [],
                }
            )
        return feedback

    def send(seq: int, kind: str, payload: dict) -> None:
        envelope = {
            "version": 1,
            "emitter_id": emitter,
            "run_path": args.run,
            "source": "runtime",
            "transport_seq": str(seq),
            "kind": kind,
            "payload": payload,
        }
        client.sendto(json.dumps(envelope).encode("utf-8"), args.socket)

    joint_count = len(metadata.get("joints") or []) if args.parallel else 4
    send(1, "hello", {})
    for index in range(args.count):
        stamp = args.start + index * 10_000
        seq = args.seq + index
        value = args.value + 0.01 * math.sin(index)
        send(
            2 + index,
            "sample",
            {
                "kind": "sample",
                "stamp_us": str(stamp),
                "state_seq": str(seq),
                "command_present": True,
                "feedback_valid": True,
                "output_valid": True,
                "imu_valid": True,
                "joint_count": joint_count,
                "q": [value + 0.1 * joint for joint in range(joint_count)],
                "dq": [0.0] * joint_count,
                "tau_ff": [0.0] * joint_count,
                "kp": [40.0] * joint_count,
                "kd": [2.0] * joint_count,
                "measured_q": [value + 0.1 * joint for joint in range(joint_count)],
                "measured_dq": [0.0] * joint_count,
                "measured_tau_est": [0.0] * joint_count,
                "output_torque": [0.0] * joint_count,
                "joint_valid": [True] * joint_count,
                "imu_orientation_rpy": [0.0, 0.0, 0.0],
                "imu_angular_velocity": [0.0, 0.0, 0.0],
                "imu_linear_acceleration": [0.0, 0.0, 0.0],
                **(
                    {"parallel_feedback": parallel_feedback(index, value)}
                    if args.parallel
                    else {}
                ),
            },
        )
    if args.fault:
        for offset, (reason, condition, name) in enumerate(
            [(6, 9, "JointVelocityExceeded"), (2, 5, "JointFeedbackStale")]
        ):
            send(
                args.count + 2 + offset,
                "fault",
                {
                    "record_seq": str(100 + offset),
                    "fault_id": "99",
                    "reason": reason,
                    "reason_name": "FeedbackInvalid" if offset else name,
                    "condition": condition,
                    "condition_name": name,
                    "joint_index": 0,
                    **({"source_name": "left_hip_motor"} if offset else {}),
                    "observed_value": 10001 if offset else -8.6,
                    "limit": 10000 if offset else 8.0,
                    "detected_stamp_us": str(args.start + offset * 10_000),
                    "sample_stamp_us": str(args.start),
                    "output_action": 1,
                    "message": name,
                },
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
