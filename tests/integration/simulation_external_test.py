"""The Sim external acceptance: real SDK processes, real DDS, the test engine.

    simulation_external_test.py <application> <robot_runtime> <external_producer> <build>

The experiment is the design's asynchronous-join case on the Fake deployment:
the SDK starts first, an independent example producer streams ExternalTarget,
the operator's `g` selects it once from Ready, and the lockstep coordinator
executes only what the application staged in its own control phase. A second
producer joining after adoption is never picked up; killing the pinned one is
the runtime's command-watchdog fallback to Damping, without an upper fault and
without an automatic takeover by the still-publishing source.

The coordinator is the phase authority: `bind_tick_target` refuses any tick
whose command cannot be traced to a completed application-phase inventory or
source state. Keeping the run free of a coordinator failure while external
targets are executed is therefore the proof that no raw producer frame bypassed
the phase inventory; the recorded lineage names the producer, the source state,
the staging step and the engine step it was written on.
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
assert (
    "229"
    in json.loads((ROOT / "tests/integration/dds_domains.json").read_text())["reserved"]
)
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tests/support/simulation"))
from fake_engine import FakeEngine  # noqa: E402
from launch_fixture import prepare, update_simulation  # noqa: E402
from simulation.main import Runner, load_bootstrap  # noqa: E402

DOMAIN = 229
IDENTITY_FIELDS = (
    "producer_id",
    "sequence",
    "source_state_seq",
    "epoch",
    "stamp_us",
)


def read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except FileNotFoundError:
        return ""


def count(pattern: str, path: Path) -> int:
    return len(re.findall(pattern, read_text(path)))


def wait_for(path: Path, pattern: str, timeout_s: float) -> str:
    """Waits for a file to match, and returns everything it holds."""

    deadline = time.monotonic() + timeout_s
    text = ""
    while time.monotonic() < deadline:
        text = read_text(path)
        if re.search(pattern, text):
            return text
        time.sleep(0.02)
    return text


def wait_until(predicate, timeout_s: float):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.02)
    return predicate()


def producer_frames(path: Path) -> dict:
    """Sequence -> source-state sequence of every frame the producer logged."""

    frames = {}
    for sequence, source in re.findall(
        r"producer=target seq=(\d+) source_state_seq=(\d+)", read_text(path)
    ):
        frames[int(sequence)] = int(source)
    return frames


class RecordingEngine(FakeEngine):
    """The deterministic engine, retaining the exact torque of each write."""

    applied = []

    def apply_torque(self, torque):
        # The control step's engine interval starts at this completed physics
        # step; the correlation is the actual engine step the design asks for.
        RecordingEngine.applied.append((self.physics_step, tuple(torque)))
        return super().apply_torque(torque)


class ObservedRunner(Runner):
    """The coordinator runner plus the external acceptance's own evidence.

    Every operator key is written on the application's own publish permit, the
    moment its control phase is open, so the press lands in one iteration
    instead of racing the loop.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.application = None
        self.press_damping = False
        self.press_init = False
        self.press_external = False
        self.press_exit = False
        self.sent_damping = False
        self.sent_init = False
        self.sent_external = False
        self.sent_exit = False
        self.staged = []
        self.proofs = []
        self.torques = []
        self.key_iterations = []

    def _send_key(self, key: bytes, flag: str, sent: str, step: int) -> None:
        if not getattr(self, flag) or getattr(self, sent):
            return
        if self.application is None or self.application.poll() is not None:
            return
        assert self.application.stdin is not None
        self.application.stdin.write(key)
        self.application.stdin.flush()
        setattr(self, sent, True)
        self.key_iterations.append((step, key.decode()))

    def _actions(self, actions):
        for action in actions:
            if (
                action.kind == "send"
                and action.peer == 3
                and action.frame is not None
                and action.frame.kind == 15
                and action.frame.payload.get("role") == 3
            ):
                step = action.frame.control_step
                if step > 0:
                    self._send_key(b"d", "press_damping", "sent_damping", step)
                    self._send_key(b"i", "press_init", "sent_init", step)
                    self._send_key(b"g", "press_external", "sent_external", step)
                    self._send_key(b"x", "press_exit", "sent_exit", step)
        return super()._actions(actions)

    def _advance(self, event):
        frame = event.frame
        if frame is not None:
            record = {
                "peer": event.peer,
                "step": frame.control_step,
                "phase": frame.phase,
            }
            if frame.kind == 3:
                record["command"] = dict(frame.payload["command"])
                record["state_seq"] = frame.payload["state_seq"]
                record["tau"] = tuple(frame.payload["tau"])
                self.torques.append(record)
            elif frame.kind == 4:
                message = dict(frame.payload["message"])
                record["message"] = message
                if message["kind"] == 5:
                    self.staged.append(record)
            elif frame.kind == 16:
                record["request"] = dict(frame.payload["request"])
                record["command"] = dict(frame.payload["command"])
                self.proofs.append(record)
        return super()._advance(event)

    def external_torques(self):
        """Unique Torque frames whose command names an external owner."""

        seen = set()
        frames = []
        for record in self.torques:
            command = record["command"]
            if command.get("sequence", 0) == 0:
                continue
            key = (record["step"], command.get("sequence"), command.get("epoch"))
            if key in seen:
                continue
            seen.add(key)
            frames.append(record)
        return frames


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("application")
    parser.add_argument("robot_runtime")
    parser.add_argument("external_producer")
    parser.add_argument("build")
    parser.add_argument(
        "--keep-work",
        type=Path,
        default=None,
        help="run in this directory and keep it instead of a temporary one",
    )
    args = parser.parse_args()
    build = Path(args.build).resolve()
    application = str(Path(args.application).resolve())
    runtime = str(Path(args.robot_runtime).resolve())
    producer_binary = str(Path(args.external_producer).resolve())
    work = (
        args.keep_work
        if args.keep_work is not None
        else Path(tempfile.mkdtemp(prefix="irmv-sim-external-"))
    )
    work.mkdir(parents=True, exist_ok=True)
    # The bootstrap binds its run identity to a directory only this user can
    # enter; a kept --keep-work directory has to carry the same mode.
    work.chmod(0o700)
    try:
        return run(application, runtime, producer_binary, build, work)
    finally:
        if args.keep_work is None:
            shutil.rmtree(work, ignore_errors=True)


def run(application, runtime, producer_binary, build, work):
    config = prepare(ROOT, build, work)
    document = json.loads(config.read_text())
    document["dds"]["domain"] = DOMAIN
    config.write_text(json.dumps(document))
    update_simulation(config, socket_directory=str(work))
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
    (work / "bootstrap.json").write_text(json.dumps(bootstrap))
    (work / "bootstrap.json").chmod(0o600)

    RecordingEngine.applied.clear()
    runner = ObservedRunner(
        load_bootstrap(work / "bootstrap.json"), work / "bridge.sock", RecordingEngine
    )
    thread = threading.Thread(target=runner.run)
    thread.start()
    processes = []
    logs = []
    producers = []
    application_process = None
    runtime_process = None

    def start_logged(name, argv):
        log = (work / name).with_suffix(".log")
        handle = log.open("w", encoding="utf-8")
        logs.append(handle)
        process = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE if name == "application" else subprocess.DEVNULL,
            stdout=handle,
            stderr=subprocess.STDOUT,
            cwd=ROOT,
        )
        processes.append(process)
        return process, log

    def stop_process(process, timeout=10):
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=timeout)

    try:
        runtime_process, runtime_log = start_logged(
            "robot_runtime", [runtime, "--config", str(config)]
        )
        application_process, application_log = start_logged(
            "application",
            [application, "--config", str(config), "--locomotion-source", "none"],
        )
        runner.application = application_process

        def app() -> str:
            return read_text(application_log)

        def app_count(pattern: str) -> int:
            return count(pattern, application_log)

        def expect_app(note: str, pattern: str, timeout_s: float = 25) -> str:
            text = app()
            if not re.search(pattern, text):
                text = wait_for(application_log, pattern, timeout_s)
            assert re.search(pattern, text), (note, pattern, text[-1600:])
            return text

        def expect_step(note: str, pattern: str, before: int, timeout_s: float) -> str:
            text = wait_until(
                lambda: app() if app_count(pattern) > before else None, timeout_s
            )
            assert text is not None, (note, pattern, app()[-1600:])
            return text

        expect_app("the sourceless run", r"\[application\] policy=none source=none")
        expect_app("the external feed", r"\[application\] external_feed=ready")
        expect_app("the initial standby", r"behavior=Standby runtime=ZeroTorque ")
        # One iteration sees the state that makes the press meaningful; the
        # press is written on a later publish permit so it cannot be consumed
        # while the behaviour is still Starting.
        standby_step = runner.coordinator.step
        assert wait_until(lambda: runner.coordinator.step >= standby_step + 20, 10), (
            "the run did not advance past Starting"
        )

        # The mandate is Standby -> Damping -> Initializing: `i` from the lower
        # ZeroTorque is refused by design, so the operator stop comes first.
        runner.press_damping = True
        expect_app("the damping stop", r"behavior=Damping runtime=Damping ", 25)
        runner.press_init = True
        expect_app("the initialization", r"behavior=Ready runtime=Tracking ", 25)
        assert "external=refused" not in app(), app()[-1200:]
        assert "external=owned" not in app(), app()[-1200:]

        producer_a, producer_a_log = start_logged(
            "producer_a",
            [
                producer_binary,
                "--config",
                str(config),
                "--domain",
                str(DOMAIN),
                "--rate",
                "50",
            ],
        )
        producers.append(producer_a)
        text = wait_for(producer_a_log, r"producer=started id=([0-9a-f]{32})", 20)
        matched = re.search(r"producer=started id=([0-9a-f]{32})", text)
        assert matched is not None, ("the producer never started", text[-1000:])
        producer_a_id = matched.group(1)
        text = wait_for(producer_a_log, r"producer=target seq=\d+", 20)
        assert re.search(r"producer=target seq=\d+", text), (
            "the producer never published",
            text[-1200:],
        )
        # The target's source state has to exist in the application's own
        # observed-state ring; waiting for the coordinator to advance past the
        # last published reference, and for a stream of frames, is the external
        # equivalent of that ring having the entry.
        assert wait_until(
            lambda: (
                count(r"producer=target seq=\d+", producer_a_log) >= 10
                and runner.coordinator.step >= 120
            ),
            20,
        ), (
            "the source never settled",
            app()[-1200:],
            read_text(producer_a_log)[-1200:],
        )
        latest_source = max(producer_frames(producer_a_log).values())
        assert wait_until(
            lambda: runner.coordinator.highest_state_seq > latest_source + 5, 20
        ), (
            "the application never observed the producer's source state",
            latest_source,
            runner.coordinator.highest_state_seq,
            app()[-1200:],
        )

        # 1. One press with exactly one eligible source: the pin and the epoch
        # are named by the application, and the runtime adopts the producer's
        # own frame sequence in the trace.
        owned_before = app_count(r"\[application\] external=owned id=")
        runner.press_external = True
        expect_step(
            "the external selection",
            r"\[application\] external=owned id=",
            owned_before,
            20,
        )
        events = re.findall(
            r"\[application\] external=owned id=([0-9a-f]{32}) "
            r"epoch=(\d+) adopted_seq=(\d+) candidate_seq=(\d+)",
            app(),
        )
        assert len(events) == 1, (
            "the press did not select exactly once",
            events,
            app()[-1600:],
        )
        owner, epoch_text, adopted_text, candidate_text = events[0]
        epoch = int(epoch_text)
        adopted = int(adopted_text)
        candidate = int(candidate_text)
        assert owner == producer_a_id, (owner, producer_a_id)
        assert adopted >= candidate, (adopted, candidate)
        assert "external=refused" not in app(), app()[-1600:]
        assert "behavior=Fault" not in app(), app()[-1600:]
        expect_app("the external ownership", r"behavior=External runtime=Tracking ", 20)
        # The producer is a DDS peer, never a lockstep participant: only the
        # runtime and application hold permits in this coordinator.
        assert runner.coordinator.peers == {2, 3}, runner.coordinator.peers

        def external_of_epoch():
            return [
                record
                for record in runner.external_torques()
                if record["command"]["producer_id"] == bytes.fromhex(producer_a_id)
                and record["command"]["epoch"] == epoch
            ]

        def distinct_external_of_epoch():
            records = {}
            for record in external_of_epoch():
                records.setdefault(record["command"]["sequence"], record)
            return [records[sequence] for sequence in sorted(records)]

        assert wait_until(lambda: len(distinct_external_of_epoch()) >= 5, 20), (
            "the runtime adopted fewer than five feed sequences",
            distinct_external_of_epoch(),
            app()[-1600:],
        )
        adopted_frames = distinct_external_of_epoch()
        sequences = [record["command"]["sequence"] for record in adopted_frames]
        assert len(set(sequences)) >= 5, sequences
        assert all(b > a for a, b in zip(sequences, sequences[1:])), sequences
        assert sequences[0] == adopted, (
            "the first executed frame is not the runtime's adopted sequence",
            sequences[0],
            adopted,
        )
        frames_a = producer_frames(producer_a_log)
        assert all(sequence in frames_a for sequence in sequences), (
            "an adopted target is not a frame of the selected process",
            sequences,
            sorted(frames_a)[:20],
        )
        assert all(
            record["command"]["source_state_seq"]
            == frames_a[record["command"]["sequence"]]
            for record in adopted_frames
        ), "the source-state lineage was rewritten"

        # The phase inventory is the only source of executable targets: every
        # adopted frame names the staged command it came from and the phase
        # step that staged it, and the coordinator proved the same association
        # for every tick without failing.
        def staged_inventory():
            staged = {}
            for record in runner.staged:
                message = record["message"]
                staged.setdefault(
                    tuple(message[field] for field in IDENTITY_FIELDS), []
                ).append(record)
            for record in runner.proofs:
                command = record["command"]
                staged.setdefault(
                    tuple(command[field] for field in IDENTITY_FIELDS), []
                ).append(
                    {
                        "peer": record["peer"],
                        "step": record["step"],
                        "phase": record["phase"],
                        "message": command,
                    }
                )
            return staged

        staged = staged_inventory()

        def lineage_of(records):
            lineage = []
            for record in records:
                command = record["command"]
                key = tuple(command[field] for field in IDENTITY_FIELDS)
                candidates = staged.get(key, [])
                assert candidates, (
                    "an executed external target was never staged in a phase",
                    record,
                    app()[-1600:],
                )
                origin = candidates[0]
                assert origin["peer"] == 3 and origin["phase"] == 2, origin
                # The staged frame of control step s is the runtime's input of
                # tick s + 1: one phase inventory, one execution step.
                assert record["step"] == origin["step"] + 1, (origin, record)
                assert record["phase"] == 1, record
                # The exact torque of this tick reached the deterministic
                # engine at the physics interval that follows the same control
                # step; the lineage therefore joins inventory, phase, producer
                # frame and the engine step it was written on.
                engine_interval = (
                    record["step"]
                    * runner.coordinator.b.control_dt_us
                    // runner.coordinator.b.physics_dt_us
                )
                # The engine worker records the completed physics interval
                # slightly after the coordinator stages the tick, so wait for
                # the write instead of reading a snapshot that can be one
                # interval behind.
                assert wait_until(
                    lambda: (engine_interval, record["tau"]) in RecordingEngine.applied,
                    5,
                ), (
                    "the adopted target torque did not reach the engine at its step",
                    record["step"],
                    engine_interval,
                    record["tau"],
                    RecordingEngine.applied[-6:],
                )
                lineage.append(
                    {
                        "producer": producer_a_id,
                        "sequence": command["sequence"],
                        "source_state_seq": command["source_state_seq"],
                        "epoch": epoch,
                        "staged_step": origin["step"],
                        "staged_phase": origin["phase"],
                        "executed_step": record["step"],
                        "executed_phase": record["phase"],
                    }
                )
            return lineage

        lineage_of(adopted_frames)
        assert runner.coordinator.failure == "", runner.coordinator.failure

        # 2. A second producer joins after adoption. Its frames are live and
        # eligible on their own, but no selection is redone: it never appears
        # in the adopted context.
        producer_b, producer_b_log = start_logged(
            "producer_b",
            [
                producer_binary,
                "--config",
                str(config),
                "--domain",
                str(DOMAIN),
                "--rate",
                "50",
            ],
        )
        producers.append(producer_b)
        text = wait_for(producer_b_log, r"producer=started id=([0-9a-f]{32})", 20)
        matched = re.search(r"producer=started id=([0-9a-f]{32})", text)
        assert matched is not None, ("the second producer never started", text[-1000:])
        producer_b_id = matched.group(1)
        assert producer_b_id != producer_a_id
        text = wait_for(producer_b_log, r"producer=target seq=\d+", 20)
        assert re.search(r"producer=target seq=\d+", text), (
            "the second producer never published",
            text[-1200:],
        )
        join_step = runner.coordinator.step
        b_frames_at_join = count(r"producer=target seq=\d+", producer_b_log)
        assert wait_until(lambda: runner.coordinator.step >= join_step + 100, 20), (
            "the run stopped advancing after the join",
            app()[-1600:],
        )
        assert count(r"producer=target seq=\d+", producer_b_log) > b_frames_at_join, (
            "the joining producer was not publishing",
            read_text(producer_b_log)[-1000:],
        )
        assert app_count(r"\[application\] external=owned id=") == 1, app()[-1600:]
        assert not any(
            record["command"]["producer_id"] == bytes.fromhex(producer_b_id)
            for record in runner.external_torques()
        ), "a producer joining after adoption entered the output"
        assert not re.search(
            r"\[application\] external=owned id=" + producer_b_id, app()
        )

        # 3. The pinned process is killed. Its only successor is the runtime's
        # command watchdog: Damping, no upper fault, and no automatic takeover
        # by the surviving stream.
        producer_a.send_signal(signal.SIGKILL)
        producer_a.wait(timeout=10)
        text = wait_for(
            application_log,
            r"behavior=Damping runtime=Damping .*stop=CommandTimeout",
            25,
        )
        assert re.search(
            r"behavior=Damping runtime=Damping .*stop=CommandTimeout", text
        ), (
            "the pinned-source loss did not fall back through the command watchdog",
            text[-2000:],
            read_text(runtime_log)[-2000:],
        )
        assert "behavior=Fault" not in app(), app()[-2000:]
        runtime_text = read_text(runtime_log)
        assert "FaultLatched" not in runtime_text, runtime_text[-2000:]
        assert 'stop="CommandTimeout"' in runtime_text, runtime_text[-2000:]
        assert "SourceStateTimeout" not in runtime_text, runtime_text[-2000:]
        last_external_step = max(
            (record["step"] for record in external_of_epoch()), default=0
        )
        non_external_steps = [
            record["step"]
            for record in runner.torques
            if record["step"] > last_external_step
            and record["command"]["sequence"] == 0
        ]
        assert non_external_steps, (
            "the runtime never left the external Tracking output",
            app()[-2000:],
            runner.torques[-10:],
        )
        damping_step = min(non_external_steps)
        fallback_step = runner.coordinator.step
        b_frames_at_fallback = count(r"producer=target seq=\d+", producer_b_log)
        assert wait_until(lambda: runner.coordinator.step >= fallback_step + 150, 20), (
            "the run stopped advancing after the fallback",
            app()[-2000:],
        )
        assert (
            count(r"producer=target seq=\d+", producer_b_log) > b_frames_at_fallback
        ), (
            "the surviving producer stopped publishing during the fallback",
            read_text(producer_b_log)[-1000:],
        )
        assert app_count(r"\[application\] external=owned id=") == 1, app()[-2000:]
        assert not any(
            record["command"]["producer_id"] == bytes.fromhex(producer_b_id)
            for record in runner.external_torques()
        ), "the surviving producer took over after the fallback"
        assert all(record["step"] < damping_step for record in external_of_epoch()), (
            "external frames were still adopted after the fallback"
        )
        assert runner.coordinator.current_target is None, (
            "the coordinator still holds an external target after the fallback",
            runner.coordinator.current_target,
        )
        # The fallback holds for the whole watched window: no delayed upper
        # fault and no lower fault travelled with it.
        assert "behavior=Fault" not in app(), app()[-2000:]
        assert "FaultLatched" not in read_text(runtime_log), read_text(runtime_log)[
            -2000:
        ]
        assert re.search(r"behavior=Damping runtime=Damping ", app()), app()[-2000:]
        # The whole external episode, not only its first five sequences, had a
        # phase staged by the application: every executed frame names the same
        # producer/sequence/source triple as the producer's own log.
        frames_a = producer_frames(producer_a_log)
        # The inventory is rebuilt after the episode: a sequence staged later in
        # the run must be judged against the whole phase record, not the early
        # snapshot that only covered the first five.
        staged = staged_inventory()
        lineage = lineage_of(distinct_external_of_epoch())
        assert all(frame["sequence"] in frames_a for frame in lineage)
        assert all(
            frame["source_state_seq"] == frames_a[frame["sequence"]]
            for frame in lineage
        ), "the source-state lineage was rewritten"
        # The producer published frames before the operator's selection that
        # no tick ever executed: raw presence is not execution. Everything the
        # runtime did execute is in the phase inventory above.
        assert sequences[0] > min(frames_a), (
            "no raw frame predates the executed lineage",
            sequences[0],
            min(frames_a),
        )
        assert runner.coordinator.failure == "", runner.coordinator.failure

        # 4. The experiment stops cleanly from the fallback state.
        runner.press_exit = True
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and application_process.poll() is None:
            time.sleep(0.02)
        assert application_process.poll() is not None, (
            "the application did not exit after the fallback",
            app()[-2000:],
        )
        assert application_process.returncode == 0, (
            "the application did not exit cleanly",
            application_process.returncode,
            app()[-2000:],
        )
        # The exit is the coordinator's own leave handshake, not a killed peer:
        # the application withdrew and the runtime remains for the experiment's
        # own shutdown.
        assert wait_until(lambda: runner.coordinator.runtime_only, 10), (
            "the application exit was not the coordinator's leave proof",
            runner.coordinator.state,
            runner.coordinator.failure,
            app()[-2000:],
        )
        assert runtime_process.poll() is None, (
            "the runtime did not remain after the clean application exit",
            read_text(runtime_log)[-2000:],
        )
        runner.request_stop()
        thread.join(5)
        assert not thread.is_alive(), "the coordinator runner did not stop"

        # Evidence for the report is kept next to the run's logs.
        (work / "lineage.json").write_text(
            json.dumps(
                {
                    "producer": producer_a_id,
                    "second_producer": producer_b_id,
                    "epoch": epoch,
                    "adopted": lineage,
                    "key_steps": runner.key_iterations,
                },
                indent=2,
            )
            + "\n"
        )
        print(
            "simulation_external_test: one press pinned "
            f"{producer_a_id} epoch {epoch}; {len(lineage)} phase-staged frames "
            "executed; late source ignored; pinned loss -> Damping/CommandTimeout"
        )
        return 0
    except AssertionError:
        print(
            "coordinator:",
            runner.coordinator.state,
            repr(runner.coordinator.failure),
            "runner alive:",
            thread.is_alive(),
            "application:",
            None if application_process is None else application_process.poll(),
            "runtime:",
            None if runtime_process is None else runtime_process.poll(),
            "step:",
            runner.coordinator.step,
            "keys:",
            runner.key_iterations,
            "flags:",
            (
                runner.press_init,
                runner.sent_init,
                runner.press_external,
                runner.sent_external,
            ),
            file=sys.stderr,
        )
        print("--- application.log ---", file=sys.stderr)
        print(read_text(work / "application.log")[-4000:], file=sys.stderr)
        print("--- robot_runtime.log ---", file=sys.stderr)
        print(read_text(work / "robot_runtime.log")[-4000:], file=sys.stderr)
        raise
    finally:
        runner.press_exit = True
        if (
            application_process is not None
            and application_process.poll() is None
            and application_process.stdin is not None
        ):
            try:
                application_process.stdin.write(b"x")
                application_process.stdin.flush()
            except (BrokenPipeError, OSError):
                pass
        runner.request_stop()
        thread.join(5)
        for producer in producers:
            stop_process(producer)
        if application_process is not None:
            stop_process(application_process)
        if runtime_process is not None:
            stop_process(runtime_process)
        for log in logs:
            log.close()


if __name__ == "__main__":
    raise SystemExit(main())
