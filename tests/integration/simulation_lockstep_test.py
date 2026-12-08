"""Actual built SDK processes, real DDS, test-only deterministic engine. Serial domain223."""

import json
import math
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
assert (
    "223"
    in json.loads((ROOT / "tests/integration/dds_domains.json").read_text())["reserved"]
)
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tests/support/simulation"))
from fake_engine import FakeEngine  # noqa: E402
from launch_fixture import policy_contract, prepare, update_simulation  # noqa: E402
from simulation.main import Runner, load_bootstrap  # noqa: E402


def run(build, delay=0, worker_delay=False, stop_pending=False, rejected_handoff=False):
    with tempfile.TemporaryDirectory(prefix="irmv-t7-") as directory:
        d = Path(directory)
        config = prepare(
            ROOT,
            build,
            d,
            offset=[0.25, 0.25] if rejected_handoff else None,
        )
        cfg = json.loads(config.read_text())
        cfg["dds"]["domain"] = 223
        update_simulation(config, socket_directory=str(d))
        fixture = json.loads((d / "deployment.json").read_text())
        if worker_delay or stop_pending:
            import importlib.util

            spec = importlib.util.spec_from_file_location(
                "fixture_generator", ROOT / "tools/make_test_model.py"
            )
            generator = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(generator)
            # Real ONNX work; no sleeps or completion injection in production workers.
            generator.save(
                d / "models",
                "delayed.onnx",
                generator.make_model(
                    generator.long_running_graph(
                        fixture["model"]["input"]["dimension"],
                        2,
                        iterations=200000 if stop_pending else 10000,
                    ),
                    fixture,
                ),
            )
        cfg["application"]["policy"]["model_path"] = str(
            d
            / "models"
            / ("delayed.onnx" if worker_delay or stop_pending else "valid.onnx")
        )
        config.write_text(json.dumps(cfg))
        # Test-only loader mode returns actual C++ normalized digests. No Python canonical hashing.
        digest = subprocess.check_output(
            [str(build / "simulation_driver_test"), str(config)], text=True
        ).split()
        bootstrap = dict(
            run_id="12" * 16,
            runtime_id="34" * 16,
            config_digest=digest[0],
            application_digest=digest[1],
            engine_digest="a" * 64,
            physics_dt_us=1000,
            control_dt_us=2000,
            engine_config=dict(q=[0, 0]),
            phase_timeout_us=3000000,
        )
        (d / "bootstrap.json").write_text(json.dumps(bootstrap))
        (d / "bootstrap.json").chmod(0o600)

        class DelayedEngine(FakeEngine):
            def step(self, n):
                if delay:
                    time.sleep(delay)
                return super().step(n)

        class ObservedRunner(Runner):
            application = None
            facts = []
            commands = []
            stop_sent = False
            stop_at = None

            def _advance(self, event):
                f = event.frame
                if f is not None:
                    if f.kind == 3:
                        self.facts.append((f.control_step, f.payload))
                    if f.kind == 4 and f.payload["message"]["kind"] == 5:
                        self.commands.append((f.control_step, f.payload["message"]))
                    if f.kind == 16:
                        self.commands.append((f.control_step, f.payload["command"]))
                return super()._advance(event)

            def _actions(self, actions):
                for a in actions:
                    if (
                        a.kind == "send"
                        and a.peer == 3
                        and a.frame.kind == 15
                        and self.application
                    ):
                        key = {60: b"d", 70: b"i", 120: b"l"}.get(a.frame.control_step)
                        if key:
                            self.application.stdin.write(key)
                            self.application.stdin.flush()
                    if delay and a.kind == "send":
                        time.sleep(delay)
                return super()._actions(actions)

        runner = ObservedRunner(
            load_bootstrap(d / "bootstrap.json"), d / "bridge.sock", DelayedEngine
        )
        thread = threading.Thread(target=runner.run)
        thread.start()
        processes = []
        logs = []
        try:
            for name in ("robot_runtime", "application"):
                log = open(d / (name + ".log"), "w+")
                logs.append(log)
                processes.append(
                    subprocess.Popen(
                        [str(build / name), "--config", str(config)],
                        stdin=subprocess.PIPE,
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        cwd=ROOT,
                    )
                )
                if name == "application":
                    runner.application = processes[-1]
                if name == "application":
                    runner.application = processes[-1]
            deadline = time.monotonic() + 40
            # Run past the last adoption boundary: the final adoption is
            # recorded at the start of the following step, so stopping exactly
            # at 180 made the compared list depend on interleaving rather than
            # on the property under test.
            while runner.coordinator.step < 210 and time.monotonic() < deadline:
                if (
                    stop_pending
                    and runner.coordinator.step == 120
                    and runner.coordinator.state == "ApplicationPhase"
                    and not runner.stop_sent
                ):
                    # Tick120 arms local inference. Wait for the actual phase to remain pending.
                    if runner.stop_at is None:
                        runner.stop_at = time.monotonic()
                    elif time.monotonic() - runner.stop_at > 0.02:
                        processes[1].stdin.write(b"x")
                        processes[1].stdin.flush()
                        runner.stop_sent = True
                if any(p.poll() is not None for p in processes):
                    break
                time.sleep(0.005)
            for log in logs:
                log.flush()
                log.seek(0)
            output = "\n".join(log.read() for log in logs)
            if stop_pending:
                assert runner.stop_sent, (
                    "did not exercise pending inference",
                    runner.coordinator.state,
                    output,
                )
                processes[1].wait(
                    timeout=max(0.01, 2 - (time.monotonic() - runner.stop_at))
                )
                assert processes[1].poll() is not None, ("stop not responsive", output)
                assert processes[1].returncode == 0, (
                    "graceful leave was not confirmed",
                    output,
                )
                assert runner.coordinator.runtime_only, runner.coordinator.failure
                assert processes[0].poll() is None, output
                assert time.monotonic() - runner.stop_at < 2, (
                    "stop exceeded host bound",
                    output,
                )
                print(
                    "PASS actual application stop while inference pending; LeaveCommitted and runtime retained"
                )
                return None
            assert runner.coordinator.step >= 210, (
                runner.coordinator.failure,
                runner.coordinator.state,
                output,
            )
            assert not runner.coordinator.failure, runner.coordinator.failure
            if rejected_handoff:
                assert "reject=Discontinuity" in output, output
                assert "stop=CommandTimeout" not in output, output
                assert "behavior=Fault" not in output, output
                assert runner.coordinator.release_state == "Fixed", output
                assert runner.coordinator.states[-1]["execution_state"] == 3, output
                proposals = [
                    c for s, c in runner.commands if s >= 120 and c["sequence"] == 1
                ]
                assert len(proposals) == 1, (
                    "rejected takeover was retried",
                    proposals,
                    output,
                )
                held = [(s, t["command"]) for s, t in runner.facts if s >= 130]
                before = next(t["command"] for s, t in runner.facts if s == 110)
                assert held and all(
                    c["epoch"] == before["epoch"]
                    and c["producer_id"] == before["producer_id"]
                    for _, c in held
                ), held
                assert held[-1][1]["sequence"] > held[0][1]["sequence"], held
                print(
                    "PASS actual SDK rejected policy handoff preserves Ready hold without retry/release/watchdog expiry"
                )
                return None
            adoptions = []
            last = None
            for step, torque in runner.facts:
                cmd = torque["command"]
                if cmd["sequence"] and cmd != last:
                    candidates = [(s, c) for s, c in runner.commands if c == cmd]
                    assert candidates, ("invented actual target", step, cmd)
                    assert candidates[-1][0] + 1 == step, (
                        "not next tick",
                        step,
                        candidates[-1],
                    )
                    assert cmd["stamp_us"] == 1 + candidates[-1][0] * 2000
                    assert cmd["source_state_seq"] <= torque["state_seq"] - 1
                    if step > 121:
                        assert cmd["source_state_seq"] == step, (
                            "policy output delayed an extra strategy period",
                            step,
                            cmd,
                        )
                    if step > 120:
                        adoptions.append(
                            (
                                step,
                                cmd["sequence"],
                                cmd["source_state_seq"],
                                cmd["stamp_us"],
                            )
                        )
                last = cmd if cmd["sequence"] else None
            assert len(adoptions) >= 5, ("no 50Hz locomotion", adoptions, output)
            assert all(b[0] - a[0] == 10 for a, b in zip(adoptions, adoptions[1:])), (
                adoptions
            )
            print("PASS actual SDK 50/500Hz next-tick adoption", adoptions)
            return adoptions
        finally:
            runner.request_stop()
            thread.join(3)
            for p in processes:
                if p.poll() is None:
                    p.send_signal(signal.SIGTERM)
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
            for log in logs:
                log.close()


def _rename_parallel_axes(value):
    """Rename the fixture's logical names to its direct-motor policy names."""
    names = {"test_left": "motor_left", "test_right": "motor_right"}
    if isinstance(value, dict):
        return {names.get(k, k): _rename_parallel_axes(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_rename_parallel_axes(v) for v in value]
    if isinstance(value, str):
        return names.get(value, value)
    return value


def _reverse_parallel_axes(value):
    """Revert the fixture's direct-motor names to its native logical names."""
    names = {"motor_left": "test_left", "motor_right": "test_right"}
    if isinstance(value, dict):
        return {names.get(k, k): _reverse_parallel_axes(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_reverse_parallel_axes(v) for v in value]
    if isinstance(value, str):
        return names.get(value, value)
    return value


def _prepare_parallel(root, build, directory):
    """A prepared logical engine whose policy layout exposes the two motors."""
    config = prepare(root, build, directory)
    cfg = json.loads(config.read_text())
    instance_path = directory / cfg["robot_instance"]
    instance = json.loads(instance_path.read_text())
    model_path = directory / instance["robot_model"]
    model = json.loads(model_path.read_text())
    simulation_path = directory / instance["simulation"]
    simulation = json.loads(simulation_path.read_text())
    model["buses"] = [
        {
            "name": "can0",
            "device_type": 41,
            "arbitration_bps": 1000000,
            "data_bps": 5000000,
            "iso_mode": True,
            "resistance_enabled": False,
        }
    ]
    model["actuators"] = {}
    for index, name in enumerate(("motor_left", "motor_right"), start=1):
        model["actuators"][name] = {
            "bus": "can0",
            "motor_id": index,
            "direction": 1,
            "reduction_ratio": 1,
            "torque_constant": 1,
            "position_min": -0.6,
            "position_max": 0.6,
            "velocity_limit": 10,
            "torque_limit": 20,
        }
    model["actuators"] = {
        name: model["actuators"][name] for name in ("motor_left", "motor_right")
    }
    model["parallel_bindings"] = [
        {
            "name": "ankle",
            "actuators": ["motor_left", "motor_right"],
            "logical_joints": ["test_left", "test_right"],
            "mechanism": "two_rod_ankle",
            "geometry": {
                "rods": [
                    {
                        "pivot": [0.03, y, 0.15],
                        "crank_cos": [0.01, 0, 0],
                        "crank_sin": [0, 0, 0.01],
                        "foot_attachment": [0.04, y, 0],
                        "length": 0.15,
                        "branch": 1,
                    }
                    for y in (-0.02, 0.02)
                ],
                "roll_origin": [0, 0, 0],
                "seed": [0, 0],
            },
        }
    ]
    model_path.write_text(json.dumps(model))
    cfg = _rename_parallel_axes(cfg)
    cfg["parallel_control_space"] = {"ankle": "direct_motor"}
    # A nonzero initialization target makes the runtime submit a real motor
    # torque, so the lockstep compares the converted logical value rather than
    # an all-zero hold.
    cfg["application"]["initialization"]["target_position"] = {
        "motor_left": 0.1,
        "motor_right": -0.1,
    }
    # The real MJCF converter names each engine actuator after its logical
    # joint; physical motor names never appear in this mapping.
    simulation["joint_mapping"] = {
        "test_left": {"joint": "test_left", "actuator": "test_left"},
        "test_right": {"joint": "test_right", "actuator": "test_right"},
    }
    simulation["parallel_channels"] = {
        "ankle": {"feedback": ["logical_joint"], "torque": "logical_joint"}
    }
    simulation["socket_directory"] = str(directory)
    simulation_path.write_text(json.dumps(simulation))
    contract = _rename_parallel_axes(policy_contract(root))
    contract_path = directory / "deployment_motor.json"
    contract_path.write_text(json.dumps(contract))
    policy_directory = directory / "models_motor"
    subprocess.run(
        [
            sys.executable,
            str(root / "tools/make_test_model.py"),
            str(policy_directory),
            str(contract_path),
        ],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    cfg["application"]["policy"]["model_path"] = str(policy_directory / "valid.onnx")
    config.write_text(json.dumps(cfg))
    return config


def run_parallel(build):
    """One prepared logical engine with a direct-motor SDK policy layout.

    The engine feedback and initial stance stay logical; the runtime receives
    derived motor coordinates and the backend converts its torque command back
    to one native logical torque per binding.
    """
    with tempfile.TemporaryDirectory(prefix="irmv-t3-parallel-") as directory:
        d = Path(directory)
        config = _prepare_parallel(ROOT, build, d)
        normalizer = build / "simulation_normalize"
        assert normalizer.is_file(), "parallel lockstep needs the normalizer"
        bootstrap = json.loads(
            subprocess.check_output([str(normalizer), str(config)], text=True)
        )
        bootstrap.pop("socket_directory")
        bootstrap.pop("asset_digest")
        bootstrap.pop("policy_path")
        engine_config = bootstrap["engine_config"]
        assert engine_config["joint_names"] == ["test_left", "test_right"], (
            engine_config
        )
        assert engine_config["actuator_names"] == [
            "test_left",
            "test_right",
        ], engine_config
        sdk_layout = bootstrap["sdk_layout"]
        assert sdk_layout["active_joint_names"] == [
            "motor_left",
            "motor_right",
        ], bootstrap
        assert engine_config["initial_joint_position"] == [0.0, 0.0]
        # The same prepared logical engine must normalize under the logical
        # policy selection too; only the active names change.
        logical = _rename_parallel_axes(
            json.loads(config.read_text()),
        )
        logical = _reverse_parallel_axes(logical)
        logical["parallel_control_space"] = {"ankle": "logical_joint"}
        logical_path = d / "run_logical.json"
        logical_path.write_text(json.dumps(logical))
        logical_normalized = json.loads(
            subprocess.check_output([str(normalizer), str(logical_path)], text=True)
        )
        logical_engine = logical_normalized["engine_config"]
        assert logical_engine["joint_names"] == engine_config["joint_names"]
        assert logical_engine["actuator_names"] == engine_config["actuator_names"]
        logical_layout = logical_normalized["sdk_layout"]
        assert logical_layout["active_joint_names"] == [
            "test_left",
            "test_right",
        ], logical_normalized
        assert (
            logical_layout["active_torque_limits"] == sdk_layout["active_torque_limits"]
        ), (logical_normalized, bootstrap)
        # The deterministic test engine takes its initial coordinates from
        # `q`; the prepared engine itself reads the logical initial stance.
        engine_config["q"] = list(engine_config["initial_joint_position"])
        bootstrap["run_id"] = "12" * 16
        bootstrap["runtime_id"] = "34" * 16
        bootstrap["phase_timeout_us"] = 3000000
        (d / "bootstrap.json").write_text(json.dumps(bootstrap))
        (d / "bootstrap.json").chmod(0o600)

        class RecordingEngine(FakeEngine):
            applied = []

            def apply_torque(self, torque):
                RecordingEngine.applied.append(tuple(torque))
                return super().apply_torque(torque)

        RecordingEngine.applied.clear()

        class ObservedParallelRunner(Runner):
            torques = []
            application = None

            def _advance(self, event):
                if event.frame is not None and event.frame.kind == 3:
                    self.torques.append(tuple(event.frame.payload["tau"]))
                return super()._advance(event)

            def _actions(self, actions):
                for action in actions:
                    if (
                        action.kind == "send"
                        and action.peer == 3
                        and action.frame.kind == 15
                        and self.application is not None
                    ):
                        key = {60: b"d", 110: b"i"}.get(action.frame.control_step)
                        if key:
                            self.application.stdin.write(key)
                            self.application.stdin.flush()
                return super()._actions(actions)

        ObservedParallelRunner.torques = []
        runner = ObservedParallelRunner(
            load_bootstrap(d / "bootstrap.json"), d / "bridge.sock", RecordingEngine
        )
        thread = threading.Thread(target=runner.run)
        thread.start()
        processes = []
        logs = []
        try:
            for name in ("robot_runtime", "application"):
                log = open(d / (name + ".log"), "w+")
                logs.append(log)
                processes.append(
                    subprocess.Popen(
                        [str(build / name), "--config", str(config)],
                        stdin=subprocess.PIPE,
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        cwd=ROOT,
                    )
                )
                if name == "application":
                    runner.application = processes[-1]
            deadline = time.monotonic() + 40
            while runner.coordinator.step < 180 and time.monotonic() < deadline:
                if runner.coordinator.failure or any(
                    p.poll() is not None for p in processes
                ):
                    break
                time.sleep(0.005)
            for log in logs:
                log.flush()
                log.seek(0)
            output = "\n".join(log.read() for log in logs)
            assert not runner.coordinator.failure, (
                runner.coordinator.failure,
                runner.coordinator.state,
                output,
            )
            assert runner.coordinator.step >= 180, (
                runner.coordinator.step,
                runner.coordinator.state,
                output,
            )
            assert all(p.poll() is None for p in processes), output
            assert RecordingEngine.applied, "engine never received a torque"
            assert all(
                len(torque) == 2 and all(math.isfinite(value) for value in torque)
                for torque in RecordingEngine.applied
            )
            nonzero = [
                torque
                for torque in ObservedParallelRunner.torques
                if any(value != 0.0 for value in torque)
            ]
            assert nonzero, (
                "no nonzero motor torque reached the logical engine",
                ObservedParallelRunner.torques[-10:],
                output,
            )
            # The engine applies exactly the logical torque the socket delivered
            # for the same step, after the backend's single conversion.
            common = min(
                len(ObservedParallelRunner.torques), len(RecordingEngine.applied)
            )
            assert common >= 100, (
                common,
                len(RecordingEngine.applied),
                len(ObservedParallelRunner.torques),
            )
            for index in range(common):
                assert (
                    RecordingEngine.applied[index]
                    == ObservedParallelRunner.torques[index]
                ), (
                    index,
                    RecordingEngine.applied[index],
                    ObservedParallelRunner.torques[index],
                )
            print(
                "PASS prepared logical engine with direct-motor policy layout"
                f" advanced {runner.coordinator.step} steps with"
                f" {len(nonzero)} nonzero logical torque frames"
            )
            return RecordingEngine.applied
        finally:
            runner.request_stop()
            thread.join(3)
            for p in processes:
                if p.poll() is None:
                    p.send_signal(signal.SIGTERM)
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
            for log in logs:
                log.close()


if __name__ == "__main__":
    build = Path(sys.argv[1]).resolve()
    baseline = run(build)
    delayed = run(build, 0.001, worker_delay=True)
    # Each arm is bounded by a control-step count, so the adoption at the stop
    # boundary may be observed on one side only. The property under test is that
    # injected delays never change WHICH step adopts a command: compare the
    # common prefix entry by entry and require a real sample of adoptions.
    common = min(len(baseline), len(delayed))
    assert common >= 5, (baseline, delayed)
    assert baseline[:common] == delayed[:common], (baseline, delayed)
    run(build, stop_pending=True)
    run(build, rejected_handoff=True)
    run_parallel(build)
