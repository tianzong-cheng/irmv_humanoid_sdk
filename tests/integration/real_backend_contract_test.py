#!/usr/bin/env python3
"""RealBackend + scripted port + real DDS contract.

Usage: real_backend_contract_test.py <helper> <source directory> <client> [application]
"""

import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "support"))
from config_layers import load_json, write_robot  # noqa: E402

DOMAIN = 80 + (os.getpid() % 80)
FAILURES = []


def check(condition, message):
    if not condition:
        FAILURES.append(message)
        print("FAIL: " + message)
    return condition


def heartbeat_lines(output):
    return [line for line in output.splitlines() if "drive_mode_" in line]


def log_field(line, name):
    for marker in (" " + name + '="', "{" + name + '="'):
        start = line.find(marker)
        if start < 0:
            continue
        start += len(marker)
        end = line.find('"', start)
        return line[start:end] if end >= 0 else None
    return None


def wait_until(predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


def heartbeat_joints(output, kind):
    return {
        log_field(line, "joint") for line in heartbeat_lines(output) if kind in line
    }


def receive_stamp_is_before_tick(line):
    stamp = log_field(line, "rx_stamp_us")
    try:
        return stamp is not None and int(stamp) < int(line.split()[1])
    except (IndexError, TypeError, ValueError):
        return False


class Runtime:
    def __init__(self, helper, config, workspace, script, arm=True, live=None):
        environment = dict(os.environ)
        if live:
            environment["IRMV_WEB_TELEMETRY_SOCKET"] = str(live)
        environment["IRMV_TEST_SCRIPT"] = script
        environment["IRMV_LOCK_DIR"] = str(workspace / "locks")
        environment["IRMV_TEST_SEND_LOG"] = str(workspace / f"{script}.jsonl")
        self.log_path = Path(environment["IRMV_TEST_SEND_LOG"])
        command = [str(helper), "--config", str(config), "--domain", str(DOMAIN)]
        if arm:
            command.append("--arm-real")
        self.process = subprocess.Popen(
            command,
            cwd=str(workspace),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env=environment,
        )
        self.lines = []
        self.lock = threading.Lock()
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def check_passive(self):
        check(self.log_path.read_text() == "", "unexpected torque submission")
        check(
            Path(str(self.log_path) + ".commands").read_text() == "",
            "unexpected motor command",
        )

    def _read(self):
        for line in self.process.stdout:
            with self.lock:
                self.lines.append(line.rstrip("\n"))

    def output(self):
        with self.lock:
            return "\n".join(self.lines)

    def wait_for(self, needle, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if needle in self.output():
                return True
            if self.process.poll() is not None:
                return needle in self.output()
            time.sleep(0.02)
        return False

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
        try:
            return self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=5)
            return None


def make_config(source, workspace, imu_required=False):
    fixture = source / "tests/support/hardware/real_two_joint.json"
    document = load_json(fixture)
    document.pop("_comment", None)
    instance = load_json(fixture.parent / document["robot_instance"])
    model = load_json(fixture.parent / instance["robot_model"])
    document["telemetry"]["directory"] = str(workspace / "logs")
    document["dds"]["domain"] = DOMAIN
    if imu_required:
        document["runtime"]["imu_required"] = True
        model["imu"] = {"baudrate": 921600}
        instance["imu"] = {"hardware_id": "USB VID:PID=0483:5740 SNR=399037573137"}
    path = workspace / ("config-imu.json" if imu_required else "config.json")
    write_robot(path, document, model, instance)
    return path


def check_fault_supervision(source, workspace, helper, application, config):
    # One unsafe sample, then healthy feedback. No activation until Reset.
    sends = workspace / "recovery.jsonl"
    commands = Path(str(sends) + ".commands")
    terminal = workspace / "terminal.log"
    env = dict(
        os.environ,
        IRMV_TEST_SCRIPT="position-recovery",
        IRMV_TEST_SEND_LOG=str(sends),
        IRMV_LOCK_DIR=str(workspace / "locks"),
        IRMV_LAUNCH_LOG_DIR=str(workspace),
    )
    with terminal.open("w") as output:
        launcher = subprocess.Popen(
            [
                sys.executable,
                str(source / "tools/sdk_launch.py"),
                "--config",
                str(config),
                "--domain",
                str(DOMAIN),
                "--runtime",
                str(helper),
                "--application",
                str(application),
                "--arm-real",
                "--stop-all",
            ],
            cwd=workspace,
            env=env,
            stdin=subprocess.PIPE,
            stdout=output,
            stderr=subprocess.STDOUT,
        )
        try:
            fault = "behavior=Fault runtime=Fault output=NoDriveOutput session=owned"
            if not check(
                wait_until(lambda: fault in terminal.read_text(), 10),
                "failed to supervise passive Fault\n" + terminal.read_text(),
            ):
                return
            time.sleep(0.3)
            check(
                "runtime in Fault: JointPositionExceeded" in terminal.read_text()
                and "behavior=Standby" not in terminal.read_text()
                and not commands.read_text()
                and not sends.read_text(),
                "passive fault did not stay latched\n" + terminal.read_text(),
            )
            launcher.stdin.write(b"r")
            launcher.stdin.flush()
            check(
                wait_until(
                    lambda: (
                        "behavior=Standby runtime=ZeroTorque" in terminal.read_text()
                    ),
                    5,
                ),
                "Reset failed to complete Boot\n" + terminal.read_text(),
            )
        finally:
            if launcher.poll() is None:
                launcher.terminate()
            launcher.wait(timeout=15)
            launcher.stdin.close()


def main() -> int:
    helper = Path(sys.argv[1]).resolve()
    source = Path(sys.argv[2]).resolve()
    client = Path(sys.argv[3]).resolve()
    with tempfile.TemporaryDirectory(prefix="irmv-real-contract-") as directory:
        workspace = Path(directory)
        (workspace / "locks").mkdir(mode=0o700)
        config = make_config(source, workspace)
        imu_config = make_config(source, workspace, imu_required=True)

        # A Real run without the operator authorization must refuse before the
        # scripted port is constructed: no open, no send, no DDS participant.
        unauthorized = Runtime(helper, config, workspace, "normal", arm=False)
        try:
            status = unauthorized.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            status = unauthorized.stop()
        unauthorized.reader.join(timeout=5)
        check(
            status not in (0, None),
            f"unauthorized start: expected a non-zero exit, got {status}\n"
            f"{unauthorized.output()}",
        )
        check(
            unauthorized.wait_for("requires --arm-real", timeout=5),
            "unauthorized start: the refusal does not name --arm-real\n"
            + unauthorized.output(),
        )
        check(
            not (workspace / "normal.jsonl").exists(),
            "unauthorized start: the scripted port was opened",
        )

        if len(sys.argv) > 4:
            check_fault_supervision(source, workspace, helper, sys.argv[4], config)

        cases = [
            ("normal", config, None, None),
            ("near-future", config, None, None),
            ("far-future", config, "FeedbackInvalid", None),
            ("write-refused", config, "WriteFailed", None),
            ("driver-error", config, None, None),
            ("position", config, "JointPositionExceeded", None),
            ("overspeed", config, "JointVelocityExceeded", None),
            ("imu-missing", imu_config, "ImuInvalid", None),
            ("heartbeat", config, None, None),
            ("heartbeat-stale", config, None, None),
        ]
        expected_heartbeat = {
            "test_left": ("can0", "1"),
            "test_right": ("can1", "7"),
        }
        for script, case_config, fault, _ in cases:
            runtime = Runtime(helper, case_config, workspace, script)
            try:
                if fault is None:
                    time.sleep(2.5)
                    output = runtime.output()
                    check(
                        "Fault" not in output, f"{script}: unexpected fault\n{output}"
                    )
                    check(
                        "runtime started" in output,
                        f"{script}: the runtime did not start",
                    )
                    if script == "driver-error":
                        for joint, (bus, motor) in expected_heartbeat.items():
                            address = f"motor={joint} bus={bus} motor_id={motor}"
                            check(
                                any(
                                    line.startswith(
                                        "robot_runtime: warning DriverError"
                                    )
                                    and address in line
                                    and "error_code=2147483648" in line
                                    for line in output.splitlines()
                                ),
                                f"missing driver warning for {address}\n" + output,
                            )
                            check(
                                any(
                                    log_field(line, "warning") == "DriverError"
                                    and log_field(line, "motor") == joint
                                    for line in output.splitlines()
                                ),
                                f"missing structured warning for {joint}\n" + output,
                            )
                    if script == "heartbeat":
                        check(
                            wait_until(
                                lambda: (
                                    set(expected_heartbeat)
                                    <= heartbeat_joints(
                                        runtime.output(), "drive_mode_changed"
                                    )
                                ),
                                timeout=5,
                            ),
                            "heartbeat: the two transition records did not "
                            "appear\n" + runtime.output(),
                        )
                    # Check exact final counts only after the reader has
                    # consumed the stopped process's remaining output.
                    status = runtime.stop()
                    runtime.reader.join(timeout=5)
                    output = runtime.output()
                    if script == "driver-error":
                        for joint, (bus, motor) in expected_heartbeat.items():
                            address = f"motor={joint} bus={bus} motor_id={motor}"
                            check(
                                any(
                                    line.startswith(
                                        "robot_runtime: warning DriverError"
                                    )
                                    and address in line
                                    and "error_code=2147483648" in line
                                    for line in output.splitlines()
                                ),
                                f"missing driver warning for {address}\n" + output,
                            )
                            check(
                                any(
                                    log_field(line, "warning") == "DriverError"
                                    and log_field(line, "motor") == joint
                                    for line in output.splitlines()
                                ),
                                f"missing structured warning for {joint}\n" + output,
                            )
                    if script == "heartbeat":
                        lines = heartbeat_lines(output)
                        observed = [
                            line for line in lines if "drive_mode_observed" in line
                        ]
                        changed = [
                            line for line in lines if "drive_mode_changed" in line
                        ]
                        check(
                            len(observed) == len(expected_heartbeat),
                            "heartbeat: expected one first observation per joint\n"
                            + output,
                        )
                        check(
                            len(changed) == len(expected_heartbeat),
                            "heartbeat: expected one Mode change per joint and no "
                            "duplicate\n" + output,
                        )
                        for joint, (bus, motor) in expected_heartbeat.items():
                            first = [
                                line
                                for line in observed
                                if log_field(line, "joint") == joint
                            ]
                            transition = [
                                line
                                for line in changed
                                if log_field(line, "joint") == joint
                            ]
                            check(
                                len(first) == 1,
                                f"heartbeat: {joint} did not have exactly one "
                                "first observation\n" + output,
                            )
                            check(
                                len(transition) == 1,
                                f"heartbeat: {joint} did not have exactly one "
                                "Mode change\n" + output,
                            )
                            if first:
                                check(
                                    log_field(first[0], "bus") == bus
                                    and log_field(first[0], "motor_id") == motor,
                                    f"heartbeat: {joint} first observation does "
                                    "not name its physical actuator\n" + output,
                                )
                            if transition:
                                check(
                                    log_field(transition[0], "bus") == bus
                                    and log_field(transition[0], "motor_id") == motor,
                                    f"heartbeat: {joint} change does not name its "
                                    "physical actuator\n" + output,
                                )
                                check(
                                    log_field(transition[0], "mode") == "2"
                                    and log_field(transition[0], "previous_mode")
                                    == "3",
                                    f"heartbeat: {joint} change does not name both "
                                    "Modes\n" + output,
                                )
                        check(
                            all(log_field(line, "fresh") == "true" for line in lines),
                            "heartbeat: a fresh snapshot was not logged fresh\n"
                            + output,
                        )
                        check(
                            all(log_field(line, "rx_stamp_us") for line in lines),
                            "heartbeat: the original receive stamp is missing\n"
                            + output,
                        )
                        check(
                            all(receive_stamp_is_before_tick(line) for line in lines),
                            "heartbeat: the receive stamp was replaced by the tick "
                            "clock\n" + output,
                        )
                        check(
                            all(log_field(line, "age_us") for line in lines),
                            "heartbeat: the sample age is missing\n" + output,
                        )
                        check(
                            not any(
                                "drive_mode_observed" in line
                                and log_field(line, "mode") == "2"
                                for line in lines
                            ),
                            "heartbeat: a repeated Mode was reported again\n" + output,
                        )
                    check(
                        status == 0,
                        f"{script}: clean stop returned {status}\n{runtime.output()}",
                    )
                    if script == "heartbeat-stale":
                        output = runtime.output()
                        lines = heartbeat_lines(output)
                        check(
                            len(lines) == len(expected_heartbeat),
                            "heartbeat-stale: expected one first observation per "
                            "joint and no duplicate\n" + output,
                        )
                        check(
                            all(log_field(line, "fresh") == "false" for line in lines),
                            "heartbeat-stale: the stale snapshot was not marked "
                            "stale\n" + output,
                        )
                        check(
                            all(log_field(line, "mode") == "1" for line in lines),
                            "heartbeat-stale: the injected Mode is missing\n" + output,
                        )
                        check(
                            all(receive_stamp_is_before_tick(line) for line in lines),
                            "heartbeat-stale: the receive stamp was replaced by "
                            "the tick clock\n" + output,
                        )
                        for joint, (bus, motor) in expected_heartbeat.items():
                            records = [
                                line
                                for line in lines
                                if log_field(line, "joint") == joint
                            ]
                            check(
                                len(records) == 1,
                                f"heartbeat-stale: {joint} did not have exactly "
                                "one first observation\n" + output,
                            )
                            if records:
                                check(
                                    log_field(records[0], "bus") == bus
                                    and log_field(records[0], "motor_id") == motor,
                                    f"heartbeat-stale: {joint} does not name its "
                                    "physical actuator\n" + output,
                                )
                else:
                    check(
                        runtime.wait_for('state="Fault"', timeout=12),
                        f"{script}: no Fault state\n{runtime.output()}",
                    )
                    check(
                        runtime.wait_for(fault, timeout=5) or fault in runtime.output(),
                        f"{script}: missing fault reason {fault}\n" + runtime.output(),
                    )
                    check(
                        runtime.wait_for("startup fault: " + fault, timeout=2),
                        f"{script}: missing supervised fault status\n"
                        + runtime.output(),
                    )
                    if script in ("position", "overspeed"):
                        output = runtime.output()
                        for joint, (bus, motor) in expected_heartbeat.items():
                            if script == "position" and joint == "test_right":
                                continue
                            address = f"motor={joint} bus={bus} motor_id={motor}"
                            check(
                                any(
                                    line.startswith("robot_runtime: fault ")
                                    and fault in line
                                    and address in line
                                    for line in output.splitlines()
                                ),
                                f"{script}: missing terminal address {address}\n"
                                + output,
                            )
                            check(
                                any(
                                    fault in line
                                    and 'condition="' in line
                                    and log_field(line, "motor") == joint
                                    and log_field(line, "bus") == bus
                                    and log_field(line, "motor_id") == motor
                                    for line in output.splitlines()
                                ),
                                f"{script}: missing structured motor details\n"
                                + output,
                            )
                        if script == "position":
                            check(
                                any(
                                    "startup fault: JointPositionExceeded" in line
                                    and "joint=test_left motor=test_left bus=can0 motor_id=1"
                                    in line
                                    for line in output.splitlines()
                                ),
                                "position: missing startup motor\n" + output,
                            )
            finally:
                if runtime.process.poll() is None:
                    runtime.stop()
                runtime.reader.join(timeout=5)

            if (fault and script != "write-refused") or script == "heartbeat-stale":
                runtime.check_passive()

        # A missing first frame must outlast the launcher's old 20 s timeout.
        # Observe the live Studio outlet beyond the former 30 s fault deadline.
        document = load_json(imu_config)
        document["telemetry"]["recorder"]["enabled"] = True
        partial = workspace / "partial.json"
        partial.write_text(json.dumps(document), encoding="utf-8")
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as live:
            path = workspace / "live.sock"
            live.bind(str(path))
            live.settimeout(3)
            runtime = Runtime(helper, partial, workspace, "motor-missing", live=path)
            try:
                first = None
                elapsed = 0
                deadline = time.monotonic() + 38
                while time.monotonic() < deadline and elapsed < 31_000_000:
                    packet = json.loads(live.recv(65536))
                    if packet["kind"] != "sample":
                        continue
                    row = packet["payload"]
                    stamp = int(row["stamp_us"])
                    if first is None:
                        first = stamp
                    elapsed = stamp - first
                    if row["execution_state"] != 0:
                        raise AssertionError(f"unexpected state: {row}")
                    if (
                        row["joint_valid"] != [True, False]
                        or row["output_action"] != 3
                        or row["send_accepted"]
                        or row["output_valid"]
                    ):
                        raise AssertionError(f"unexpected partial pose: {row}")
                check(
                    elapsed >= 31_000_000
                    and "startup ready" not in runtime.output()
                    and runtime.process.poll() is None,
                    "missing motor did not preserve passive Boot telemetry\n"
                    + runtime.output(),
                )
            finally:
                runtime.stop()
                runtime.reader.join(timeout=5)

            runtime.check_passive()
            for diagnostic in (
                "feedback can0 1/1 OK",
                "feedback can1 0/1 NO FEEDBACK",
                "feedback missing can1 0x007 test_right",
            ):
                check(diagnostic in runtime.output(), f"missing {diagnostic}")

        # The real DDS handshake enters Tracking and a nonzero target reaches
        # the port. The closing stop sends a zero frame after it.
        contract = Runtime(helper, config, workspace, "contract")
        client_result = subprocess.run(
            [
                str(client),
                "--mode",
                "supervisor",
                "--scenario",
                "contract",
                "--domain",
                str(DOMAIN),
                "--config",
                str(config),
            ],
            cwd=str(workspace),
            text=True,
            capture_output=True,
            timeout=30,
        )
        check(
            client_result.returncode == 0,
            "contract client failed\n" + client_result.stdout + client_result.stderr,
        )
        contract.stop()
        check(
            (workspace / "contract.jsonl.commands").read_text().splitlines()
            == ["enable", "enable"],
            "the healthy run must enable each motor exactly once",
        )
        contract_log = workspace / "contract.jsonl"
        if check(contract_log.exists(), "contract run wrote no send log"):
            records = [
                json.loads(line) for line in contract_log.read_text().splitlines()
            ]
            non_zero = [
                index
                for index, record in enumerate(records)
                if abs(record["torque0"]) > 0.5
            ]
            check(bool(non_zero), "the contract run never sent the nonzero target")
            if non_zero:
                check(
                    len(non_zero) >= 10,
                    "too few nonzero tracking frames: %d" % len(non_zero),
                )
                # q_target 0.05, measured q 0, kp 40: the PD target is 2 Nm.
                first = records[non_zero[0]]
                check(
                    1.5 <= abs(first["torque0"]) <= 2.5,
                    "the first tracking torque is not the PD result: %s" % first,
                )
                check(
                    abs(first["torque0"] - first["torque1"]) < 1e-9,
                    "the two identical joints were not commanded alike",
                )
                check(
                    all(abs(record["torque0"]) <= 20.0 for record in records),
                    "a recorded torque exceeds the configured limit",
                )
                check(
                    any(
                        record["torque0"] == 0.0 and record["accepted"]
                        for record in records[non_zero[-1] + 1 :]
                    ),
                    "no zero frame followed the last nonzero target",
                )
                check(
                    records[-1]["torque0"] == 0.0 and records[-1]["accepted"],
                    "the last accepted frame was not zero",
                )
            check(
                all(record["accepted"] for record in records),
                "the contract run had a rejected write",
            )

        # The normal run recorded only zero torque frames and no non-zero target.
        log = workspace / "normal.jsonl"
        if check(log.exists(), "normal run wrote no send log"):
            for line in log.read_text().splitlines():
                record = json.loads(line)
                check(
                    record["torque0"] == 0.0 and record["torque1"] == 0.0,
                    "normal run sent a non-zero target: " + line,
                )
            check(len(log.read_text().splitlines()) > 0, "normal run sent no frame")
        # The write-refused run really attempted a write after the accepted
        # prefix instead of failing on a fabricated result.
        refused = workspace / "write-refused.jsonl"
        if check(refused.exists(), "write-refused wrote no send log"):
            records = [json.loads(line) for line in refused.read_text().splitlines()]
            check(
                any(not record["accepted"] for record in records),
                "write-refused never logged a rejected attempt",
            )

    if FAILURES:
        print(f"{len(FAILURES)} check(s) failed")
        return 1
    print("real backend contract passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
