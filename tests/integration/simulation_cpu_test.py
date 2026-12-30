"""Real native CPU physics, both SDK peers and independent Python protocol replay."""

import json
import os
import pty
import shutil
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from sim_launch import Experiment  # noqa: E402
from simulation.evaluate import audit_evidence  # noqa: E402
from simulation.main import load_bootstrap  # noqa: E402


def wait_for(experiment, mode):
    path = experiment.directory / "application.log"
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        if f"behavior={mode} " in path.read_text():
            return
        if not experiment.thread.is_alive() or any(
            child.poll() is not None for child in experiment.children
        ):
            break
        time.sleep(0.01)
    raise AssertionError(
        (mode, path, path.read_text(), experiment.runner.coordinator.failure)
    )


def run(build, directory):
    config = ROOT / "config/irmv_fixed_neck"
    profile = json.loads((config / "simulation.json").read_text())
    profile["engine"] = "mujoco_cpu"
    path = directory / "cpu.json"
    path.write_text(json.dumps(profile))
    master, slave = pty.openpty()
    exp = Experiment(
        config / "run.json",
        build / "robot_runtime",
        build / "application",
        simulation_path=path,
        domain=223,
        application_stdin=slave,
        locomotion_source="none",
    )
    try:
        exp.start()
        wait_for(exp, "Standby")
        os.write(master, b"d")
        wait_for(exp, "Damping")
        os.write(master, b"i")
        wait_for(exp, "Ready")
        exp.runner.request_shutdown()
        assert exp.wait() == 0, exp.evidence
    finally:
        exp.close()
        os.close(master)
        os.close(slave)
    assert exp.evidence["child_codes"] == [0, 0] and exp.evidence["stop_proven"]
    bootstrap = load_bootstrap(exp.directory / "bootstrap.json")
    assert bootstrap.engine == "mujoco_cpu"
    context = {}
    # Ready is deliberately still held. Check the protocol, not locomotion.
    try:
        audit_evidence(
            exp.directory / "simulation.jsonl",
            bootstrap,
            0,
            {},
            (0, 0, 0),
            context=context,
        )
    except ValueError as exc:
        if str(exc) != "base never released":
            raise
    assert context["protocol_replay_complete"], context
    assert context["summary"]["measured_feedback_complete"]
    # The initial pose precedes peer startup. No subsequent physics result
    # may represent more elapsed time than has passed on the host.
    origin = None
    with (exp.directory / "simulation.jsonl").open() as stream:
        for line in stream:
            if '"event_feedback"' not in line:
                continue
            feedback = json.loads(line)["feedback"]
            if origin is None:
                assert feedback["physics_step"] == 0
                origin = feedback["host_stamp_us"]
            elapsed = feedback["host_stamp_us"] - origin
            simulated = feedback["physics_step"] * bootstrap.physics_dt_us
            assert simulated <= elapsed, (simulated, elapsed)
    assert origin is not None
    if exp.snapshot:
        shutil.rmtree(exp.snapshot.directory)


if __name__ == "__main__":
    build = Path(sys.argv[1]).resolve()
    with tempfile.TemporaryDirectory(prefix="irmv-native-") as tmp:
        os.chdir(tmp)
        Path("logs").mkdir()
        run(build, Path(tmp))
