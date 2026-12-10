#!/usr/bin/env python3
"""The external target acceptance: the real application, the real runtime and
the real example producer process, over real DDS, driven through a terminal.

    external_producer_test.py <application> <robot_runtime> <external_producer> <source-root>

What this proves that no unit test can: the independent feed, in its process
form. There is no handshake: a producer process is useful only while it
publishes a healthy, current, layout-correct ExternalTarget, and the operator's
`g` selects exactly the one eligible source observed at that press. The test
covers the refusal with no source, the refusal with two eligible sources, a
source joining after the selection (it cannot appear in the adopted epoch), the
loss of the pinned publisher (the runtime falls back to Damping while the other
source keeps publishing and can never take over), and an explicit reinitialize
plus `g` that hands a new epoch to that other source with a fresh sequence
lineage.

The deployment is the shipped Fake configuration, so no model, no simulator and
no training environment is involved. Nothing here is a machine limit.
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
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "support"))
from config_layers import resolve_model, write_deployment  # noqa: E402

DOMAIN = 153
KEYS = {
    "damping": b"d",
    "initialize": b"i",
    "start_locomotion": b"l",
    "start_external": b"g",
    "exit": b"x",
}


def wait_for(path: Path, pattern: str, timeout_s: float) -> str:
    """Waits until the file contains the pattern, and returns everything it holds."""

    deadline = time.monotonic() + timeout_s
    text = ""
    while time.monotonic() < deadline:
        if path.exists():
            text = path.read_text(encoding="utf-8", errors="replace")
            if re.search(pattern, text):
                return text
        time.sleep(0.05)
    return text


def read_json_lines(path: Path) -> list:
    """One list of the parseable JSON records of a file, empty if it is absent."""

    if not path.exists():
        return []
    records = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return records


def targets_of_epoch(trace_path: Path, epoch: int) -> list:
    """The targets of one epoch the runtime really adopted, deduplicated."""

    targets = []
    last = None
    for record in read_json_lines(trace_path):
        if record.get("kind") != "tick":
            continue
        target = record.get("target")
        if not record.get("target_present") or not isinstance(target, dict):
            continue
        if int(target.get("epoch", 0)) != epoch:
            continue
        identity = (target.get("epoch"), target.get("command_seq"))
        if identity == last:
            continue
        last = identity
        targets.append(target)
    return targets


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("application")
    parser.add_argument("robot_runtime")
    parser.add_argument("external_producer")
    parser.add_argument("source_root", type=Path)
    parser.add_argument(
        "--keep-work",
        type=Path,
        default=None,
        help="run in this directory and keep it, instead of a temporary one",
    )
    args = parser.parse_args()
    application = args.application
    runtime = args.robot_runtime
    producer_binary = args.external_producer
    source_root = args.source_root.resolve()
    # The children run in their own working directory: a relative binary path
    # would be resolved against that directory and not against the caller's.
    application = str(Path(application).resolve())
    runtime = str(Path(runtime).resolve())
    producer_binary = str(Path(producer_binary).resolve())
    failures: list[str] = []

    def fail(note: str) -> None:
        # Reported as it happens: a deployment that does not even start has to be
        # diagnosable from the test output alone.
        failures.append(note)
        print(f"external_producer_test: {note}", file=sys.stderr, flush=True)

    work = (
        args.keep_work
        if args.keep_work is not None
        else Path(tempfile.mkdtemp(prefix="irmv-external-"))
    )
    work.mkdir(parents=True, exist_ok=True)
    try:
        return run(
            application, runtime, producer_binary, source_root, work, failures, fail
        )
    finally:
        if args.keep_work is None:
            shutil.rmtree(work, ignore_errors=True)


def run(application, runtime, producer_binary, source_root, work, failures, fail):
    runtime_log = work / "runtime.log"
    application_log = work / "application.log"
    runtime_out = runtime_log.open("w", encoding="utf-8")
    application_out = application_log.open("w", encoding="utf-8")
    trace_path = work / "trace_run1.jsonl"

    # The recorder on, in this run's own directory: the external context is what
    # the session sidecar has to describe - the producer process the runtime
    # pinned, the gains its frames declared, and no invented model - joined to
    # the runtime's own trace by the identity they share.
    runs_directory = work / "runs"
    runs_directory.mkdir(parents=True, exist_ok=True)
    document = json.loads((source_root / "config" / "fake" / "run.json").read_text())
    document["telemetry"]["recorder"] = {
        "enabled": True,
        "sample_hz": 100,
        "queue_capacity": 256,
        "directory": str(runs_directory),
    }
    config_path = work / "sdk.json"
    write_deployment(
        source_root / "config" / "fake" / "run.json", config_path, document
    )

    # The producer owns its identity and validates its own command line before
    # any DDS entity exists. A process-ID override is not an alias to keep: it
    # would let two producers carry the same key.
    for arguments in (
        ["--producer-id", "00" * 16],
        ["--rate", "0"],
    ):
        result = subprocess.run(
            [producer_binary, "--config", str(config_path), *arguments],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            cwd=work,
        )
        if result.returncode != 2:
            fail(f"the producer accepted {arguments}: exit {result.returncode}")

    application_process = None
    producers: list = []
    runtime_process = subprocess.Popen(
        [
            runtime,
            "--config",
            str(config_path),
            "--domain",
            str(DOMAIN),
            "--fake-scenario",
            str(source_root / "tests" / "support" / "fake_static.json"),
            "--output-trace",
            str(trace_path),
        ],
        stdout=runtime_out,
        stderr=subprocess.STDOUT,
        cwd=work,
    )
    try:
        text = wait_for(runtime_log, r'state="ZeroTorque"', 20)
        if 'state="ZeroTorque"' not in text:
            fail(f"the runtime never reached ZeroTorque: {text[-800:]}")
            return 1

        # The application runs no local policy: the Fake deployment carries no
        # model. The feed is read by every run, and `g` is the only thing that
        # can propose a producer.
        application_process = subprocess.Popen(
            [
                application,
                "--config",
                str(config_path),
                "--domain",
                str(DOMAIN),
            ],
            stdin=subprocess.PIPE,
            stdout=application_out,
            stderr=subprocess.STDOUT,
            cwd=work,
        )

        def app_text() -> str:
            return application_log.read_text(encoding="utf-8", errors="replace")

        def count(pattern: str) -> int:
            return len(re.findall(pattern, app_text()))

        def expect(note: str, pattern: str, timeout_s: float = 25) -> str:
            text = app_text()
            if not re.search(pattern, text):
                text = wait_for(application_log, pattern, timeout_s)
            if not re.search(pattern, text):
                fail(f"{note}: {pattern!r} never appeared; tail: {text[-900:]}")
            return text

        def wait_more(note: str, pattern: str, before: int, timeout_s: float) -> str:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                text = app_text()
                if len(re.findall(pattern, text)) > before:
                    return text
                time.sleep(0.05)
            fail(f"{note}: no new {pattern!r} within {timeout_s:.0f} s")
            return app_text()

        def key(name: str) -> None:
            assert application_process is not None
            assert application_process.stdin is not None
            application_process.stdin.write(KEYS[name])
            application_process.stdin.flush()

        def last_status() -> str:
            lines = re.findall(r"\[application\] behavior=.*", app_text())
            return lines[-1] if lines else ""

        def producer_text(item) -> str:
            return item[2].read_text(encoding="utf-8", errors="replace")

        def target_count(item) -> int:
            return len(re.findall(r"producer=target seq=\d+", producer_text(item)))

        producer_index = 0

        def start_producer():
            nonlocal producer_index
            producer_index += 1
            log = work / f"producer_{producer_index}.log"
            log_out = log.open("w", encoding="utf-8")
            process = subprocess.Popen(
                [
                    producer_binary,
                    "--config",
                    str(config_path),
                    "--domain",
                    str(DOMAIN),
                    "--rate",
                    "50",
                ],
                stdout=log_out,
                stderr=subprocess.STDOUT,
                cwd=work,
            )
            item = (process, log_out, log)
            producers.append(item)
            text = wait_for(log, r"producer=started id=([0-9a-f]{32})", 15)
            matched = re.search(r"producer=started id=([0-9a-f]{32})", text)
            if matched is None:
                fail(f"a producer never started; tail: {text[-600:]}")
                return item, None
            text = wait_for(log, r"producer=target seq=\d+ source_state_seq=\d+", 15)
            if not re.search(r"producer=target seq=\d+ source_state_seq=\d+", text):
                fail(f"a producer never published a target; tail: {text[-800:]}")
            return item, matched.group(1)

        def stop_producer(item, sig: int) -> None:
            process = item[0]
            if process.poll() is None:
                process.send_signal(sig)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=10)

        def wait_targets(note: str, epoch: int, minimum: int, timeout_s: float) -> list:
            deadline = time.monotonic() + timeout_s
            targets: list = []
            while time.monotonic() < deadline:
                targets = targets_of_epoch(trace_path, epoch)
                if len(targets) >= minimum:
                    return targets
                time.sleep(0.1)
            fail(
                f"{note}: the runtime trace holds {len(targets)} adopted targets "
                f"of epoch {epoch}, not {minimum}"
            )
            return targets

        expect("the external feed", r"\[application\] external_feed=ready")
        expect("the sourceless policy", r"\[application\] policy=none source=none")
        expect("the handover", r"behavior=Standby runtime=ZeroTorque ")
        damping_count = count(r"behavior=Damping runtime=Damping ")
        key("damping")
        wait_more(
            "the damping stop", r"behavior=Damping runtime=Damping ", damping_count, 15
        )
        ready_count = count(r"behavior=Ready runtime=Tracking ")
        key("initialize")
        wait_more(
            "the initialization", r"behavior=Ready runtime=Tracking ", ready_count, 25
        )

        # 0. The sourceless run: the locomotion key is an explicit, observable
        # refusal - one line per press - not a silent no-op. It must not arm a
        # source, enter Locomotion or latch a fault, and it must leave the
        # independent external mode exactly as it was for the `g` cases below.
        refusal = r"\[application\] locomotion=unavailable reason=no-policy"
        if count(refusal) != 0:
            fail("a locomotion refusal was reported before the key was pressed")
        if count(r"behavior=Fault") != 0:
            fail("the sourceless run faulted before the locomotion key")
        key("start_locomotion")
        wait_more("the sourceless locomotion refusal", refusal, 0, 5)
        time.sleep(0.3)
        if count(refusal) != 1:
            fail("one locomotion press was not refused exactly once")
        if count(r"behavior=Locomotion") != 0:
            fail("the sourceless run entered Locomotion")
        if count(r"behavior=Fault") != 0:
            fail("the sourceless locomotion press latched a fault")
        if count(r"external=(pending|owned|refused)") != 0:
            fail("the sourceless locomotion press touched the external mode")
        if not re.search(
            r"behavior=Ready runtime=Tracking .* external=-", last_status()
        ):
            fail(f"the locomotion refusal left Ready: {last_status()}")

        # 1. No producer at all: one press is one attempted selection. It is
        # refused, the Ready hold is untouched, and nothing was armed to retry.
        if count(r"external=refused") != 0:
            fail("an external attempt was refused before any key was pressed")
        key("start_external")
        wait_more("the empty selection", r"external=refused", 0, 5)
        time.sleep(0.3)
        if count(r"external=refused") != 1:
            fail("the empty selection was not refused exactly once")
        if count(r"external=(pending|owned)") != 0:
            fail("a selection with no producer became a request")
        if not re.search(
            r"behavior=Ready runtime=Tracking .* external=-", last_status()
        ):
            fail(f"the empty selection left Ready: {last_status()}")
        if "behavior=Fault" in app_text():
            fail("the empty selection latched a fault")

        # 1b. One producer starts after the application (a late join). The
        # next press selects exactly it, and the runtime trace proves the
        # adoption. The stopping key then withdraws it before the next phase.
        producer_late, id_late = start_producer()
        if id_late is None:
            return 1
        owned_before = count(r"\[application\] external=owned id=")
        external_before = count(r"behavior=External runtime=Tracking ")
        key("start_external")
        selected = wait_more(
            "the late join selection",
            r"\[application\] external=owned id=",
            owned_before,
            15,
        )
        late_events = re.findall(
            r"\[application\] external=owned id=([0-9a-f]{32}) "
            r"epoch=(\d+) adopted_seq=(\d+) candidate_seq=(\d+)",
            selected,
        )
        if len(late_events) != owned_before + 1:
            fail("the late join was not selected exactly once")
            return 1
        if late_events[-1][0] != id_late:
            fail(f"the late join selection is {late_events[-1][0]}, not {id_late}")
        late_epoch = int(late_events[-1][1])
        if int(late_events[-1][2]) < int(late_events[-1][3]):
            fail("the runtime adopted a sequence before the application candidate")
        wait_more(
            "the late join ownership",
            r"behavior=External runtime=Tracking ",
            external_before,
            15,
        )
        if not wait_targets("the stream of the late join", late_epoch, 3, 15):
            fail("the late join was authorized but never adopted")
        damping_count = count(r"behavior=Damping runtime=Damping ")
        key("damping")
        wait_more(
            "the stop of the late join",
            r"behavior=Damping runtime=Damping ",
            damping_count,
            15,
        )
        # The stopped context's process is retired too: the next phase needs
        # exactly the two sources it starts, not a third still publishing.
        stop_producer(producer_late, signal.SIGTERM)
        ready_count = count(r"behavior=Ready runtime=Tracking ")
        key("initialize")
        wait_more(
            "the reinitialization after the late join",
            r"behavior=Ready runtime=Tracking ",
            ready_count,
            25,
        )

        # 2. Two eligible producers: a selection is ambiguous, so the press is
        # refused exactly once. It is never a runtime rejection and never a
        # fault, and the Ready hold keeps publishing.
        producer_a, id_a = start_producer()
        producer_b, id_b = start_producer()
        if id_a is None or id_b is None:
            return 1
        if len({id_late, id_a, id_b}) != 3:
            fail("two producer processes generated the same identity")
        time.sleep(0.4)
        requests_before = count(r"external=(pending|owned)")
        key("start_external")
        wait_more("the ambiguous selection", r"external=refused", 1, 5)
        time.sleep(0.3)
        if count(r"external=refused") != 2:
            fail("the ambiguous selection was not refused exactly once")
        if count(r"external=(pending|owned)") != requests_before:
            fail("an ambiguous selection became a request")
        if "behavior=Fault" in app_text():
            fail("the ambiguous selection latched a fault")
        if not re.search(
            r"behavior=Ready runtime=Tracking .* external=-", last_status()
        ):
            fail(f"the ambiguous selection left Ready: {last_status()}")

        # One source remains after B is stopped, so the next press has exactly
        # one eligible candidate. A is selected; its identity and the epoch the
        # runtime granted are both observable.
        stop_producer(producer_b, signal.SIGTERM)
        time.sleep(0.6)
        before = target_count(producer_a)
        time.sleep(0.3)
        if target_count(producer_a) <= before:
            fail("the surviving producer stopped publishing before selection")

        owned_before = count(r"\[application\] external=owned id=")
        external_before = count(r"behavior=External runtime=Tracking ")
        key("start_external")
        selected = wait_more(
            "the selection of A",
            r"\[application\] external=owned id=",
            owned_before,
            15,
        )
        events = re.findall(
            r"\[application\] external=owned id=([0-9a-f]{32}) "
            r"epoch=(\d+) adopted_seq=(\d+) candidate_seq=(\d+)",
            selected,
        )
        if len(events) != owned_before + 1:
            fail("the selection of A was not reported exactly once")
            return 1
        owner_a, epoch_a, adopted_a, candidate_a = events[-1]
        epoch_a = int(epoch_a)
        adopted_a = int(adopted_a)
        candidate_a = int(candidate_a)
        if adopted_a < candidate_a:
            fail("the runtime adopted a sequence before the application candidate")
        if owner_a != id_a:
            fail(f"the selected producer is {owner_a}, not {id_a}")
        wait_more(
            "the external ownership",
            r"behavior=External runtime=Tracking ",
            external_before,
            15,
        )

        targets_a = wait_targets("the stream of A", epoch_a, 10, 15)
        sequences_a = [int(target["command_seq"]) for target in targets_a]
        if any(target.get("producer_id") != id_a for target in targets_a):
            fail("an adopted target of A's epoch names another producer")
        if any(
            later <= earlier for earlier, later in zip(sequences_a, sequences_a[1:])
        ):
            fail("the adopted target sequence of A's epoch is not strictly increasing")
        if sequences_a and sequences_a[0] > adopted_a:
            fail(
                f"the trace starts after the runtime's adopted sequence: "
                f"{sequences_a[0]} > {adopted_a}"
            )
        if sequences_a and sequences_a[-1] < adopted_a:
            fail(
                f"the trace does not reach the runtime's adopted sequence: "
                f"{sequences_a[-1]} < {adopted_a}"
            )

        # 3. A third process joins after the adoption. It is a live, eligible
        # source, but the selection is not redone and the runtime keeps
        # consuming only A: no sample of the newcomer may appear in A's epoch.
        producer_c, id_c = start_producer()
        if id_c is None:
            return 1
        if id_c in (id_late, id_a, id_b):
            fail("a new producer reused an identity of an earlier process")
        time.sleep(0.4)
        c_targets_before = target_count(producer_c)
        time.sleep(1.2)
        targets_a = targets_of_epoch(trace_path, epoch_a)
        if not targets_a:
            fail("A's epoch stopped being adopted while A was alive")
        elif any(target.get("producer_id") != id_a for target in targets_a):
            fail(
                "a producer joining after adoption appeared in the adopted epoch: "
                f"{sorted({target.get('producer_id') for target in targets_a})}"
            )
        if count(r"\[application\] external=owned id=") != owned_before + 1:
            fail("a producer joining after adoption was selected")
        if target_count(producer_c) <= c_targets_before:
            fail("the joining producer was not actually publishing")

        # 4. A is lost while B is still active. The pinned publisher alone
        # keeps the context alive, so its loss is the runtime's CommandTimeout
        # fallback: Damping without an upper fault, and no automatic takeover by
        # the eligible source that is still publishing.
        damping_before = count(r"behavior=Damping runtime=Damping ")
        stop_producer(producer_a, signal.SIGKILL)
        wait_more(
            "the fallback after A was lost",
            r"behavior=Damping runtime=Damping ",
            damping_before,
            15,
        )
        if "behavior=Fault" in app_text():
            fail("the application faulted when the pinned producer was lost")
        c_targets_before = target_count(producer_c)
        time.sleep(0.6)
        if target_count(producer_c) <= c_targets_before:
            fail("the surviving producer stopped publishing during the fallback")
        if not re.search(
            r"behavior=Damping runtime=Damping .* external=-", last_status()
        ):
            fail(f"the fallback did not settle in Damping: {last_status()}")
        rows = read_json_lines(trace_path)
        damping_index = next(
            (index for index, row in enumerate(rows) if row.get("state") == "Damping"),
            None,
        )
        if damping_index is None:
            fail("the runtime trace never observed the Damping fallback")
        elif any(
            row.get("target_present")
            and isinstance(row.get("target"), dict)
            and row["target"].get("producer_id") == id_c
            for row in rows[damping_index + 1 :]
        ):
            fail("the surviving producer took over after the pinned source was lost")
        time.sleep(0.8)
        if count(r"\[application\] external=owned id=") != owned_before + 1:
            fail("a source was adopted automatically after the fallback")
        if "behavior=Fault" in app_text():
            fail("the fallback latched a fault")

        # 5. Reinitialize, then press `g` explicitly: the one remaining source
        # is adopted under a new epoch, and the runtime trace proves that its
        # frames carry the newcomer's own continuing sequence lineage.
        ready_count = count(r"behavior=Ready runtime=Tracking ")
        key("initialize")
        wait_more(
            "the reinitialization", r"behavior=Ready runtime=Tracking ", ready_count, 25
        )
        external_before = count(r"behavior=External runtime=Tracking ")
        key("start_external")
        selected = wait_more(
            "the handover to B",
            r"\[application\] external=owned id=",
            owned_before + 1,
            15,
        )
        events = re.findall(
            r"\[application\] external=owned id=([0-9a-f]{32}) "
            r"epoch=(\d+) adopted_seq=(\d+) candidate_seq=(\d+)",
            selected,
        )
        if len(events) != owned_before + 2:
            fail("the handover to B was not reported exactly once")
            return 1
        owner_b, epoch_b, adopted_b, candidate_b = events[-1]
        epoch_b = int(epoch_b)
        adopted_b = int(adopted_b)
        candidate_b = int(candidate_b)
        if adopted_b < candidate_b:
            fail("the runtime adopted a sequence before the application candidate")
        if owner_b != id_c:
            fail(f"the handover selected {owner_b}, not the surviving producer {id_c}")
        if epoch_b <= epoch_a:
            fail(f"the handover epoch {epoch_b} is not newer than {epoch_a}")
        wait_more(
            "the handover ownership",
            r"behavior=External runtime=Tracking ",
            external_before,
            15,
        )

        targets_b = wait_targets("the stream of B", epoch_b, 10, 15)
        sequences_b = [int(target["command_seq"]) for target in targets_b]
        if any(target.get("producer_id") != id_c for target in targets_b):
            fail("an adopted target of B's epoch names another producer")
        if any(
            later <= earlier for earlier, later in zip(sequences_b, sequences_b[1:])
        ):
            fail("the adopted target sequence of B's epoch is not strictly increasing")
        if sequences_b and sequences_b[0] > adopted_b:
            fail(
                f"the trace starts after the runtime's adopted sequence: "
                f"{sequences_b[0]} > {adopted_b}"
            )
        if sequences_b and sequences_b[-1] < adopted_b:
            fail(
                f"the trace does not reach the runtime's adopted sequence: "
                f"{sequences_b[-1]} < {adopted_b}"
            )
        published_b = {
            int(value)
            for value in re.findall(
                r"producer=target seq=(\d+)", producer_text(producer_c)
            )
        }
        if not published_b:
            fail("the surviving producer log holds no published sequence")
        if any(sequence not in published_b for sequence in sequences_b):
            fail("the adopted targets are not frames of the producer's own lineage")

        # The selected command ends with the ordinary damping stop and exit.
        damping_count = count(r"behavior=Damping runtime=Damping ")
        key("damping")
        wait_more(
            "the final stop", r"behavior=Damping runtime=Damping ", damping_count, 15
        )
        key("exit")
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and application_process.poll() is None:
            time.sleep(0.1)
        if application_process.poll() is None:
            fail("the application did not exit after the final damping stop")
        elif application_process.returncode != 0:
            fail(f"the application exited {application_process.returncode}")

        runtime_text = runtime_log.read_text(encoding="utf-8", errors="replace")
        if 'to="Tracking"' not in runtime_text:
            fail(
                f"the runtime never authorized a tracking context; tail: {runtime_text[-900:]}"
            )
        if "FaultLatched" in runtime_text:
            fail("the runtime latched a fault")
    finally:
        for process, log_out, _ in producers:
            if process.poll() is None:
                process.send_signal(signal.SIGTERM)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=10)
            log_out.close()
        if application_process is not None and application_process.poll() is None:
            application_process.send_signal(signal.SIGTERM)
            try:
                application_process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                application_process.kill()
                application_process.wait(timeout=10)
        if runtime_process.poll() is None:
            runtime_process.send_signal(signal.SIGTERM)
            try:
                runtime_process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                runtime_process.send_signal(signal.SIGKILL)
                runtime_process.wait(timeout=10)
        application_out.close()
        runtime_out.close()

    # The session sidecar: two external contexts (A and the explicit handover to
    # the surviving producer), each naming the process the runtime pinned, with
    # no invented model. Every line has to join the runtime's own trace by the
    # identity the two share.
    app_runs = sorted(
        path
        for path in (work / "runs").iterdir()
        if path.is_dir() and path.name.startswith("app_run_")
    )
    sidecar = app_runs[0] / "policy_sessions.jsonl" if app_runs else None
    if len(app_runs) != 1 or sidecar is None or not sidecar.is_file():
        fail(
            "the application run directory with its session sidecar was not "
            f"written; runs/{sorted(path.name for path in (work / 'runs').iterdir())}"
        )
    else:
        events = read_json_lines(sidecar)
        if len(events) != 3:
            fail(
                f"the sidecar holds {len(events)} session(s), not the three external "
                "contexts of this run"
            )
        trace_rows = [
            row for row in read_json_lines(trace_path) if row.get("kind") == "tick"
        ]
        joined = {
            (row["session_id"], int(row["epoch"]), row["producer_id"])
            for row in trace_rows
            if "session_id" in row and "epoch" in row and "producer_id" in row
        }
        names = {joint["name"] for joint in resolve_model(config_path)["joints"]}
        recorded_producers = set()
        for event in events:
            if (
                event.get("schema") != "irmv.policy_session"
                or event.get("version") != 2
            ):
                fail(
                    f"a sidecar line is not this schema: {event.get('schema')} v{event.get('version')}"
                )
            if event.get("source") != "external":
                fail(f"an external run recorded source={event.get('source')}")
            if (event.get("model") or {}).get("name"):
                fail(
                    "an external run invented a model name: "
                    f"{(event.get('model') or {}).get('name')}"
                )
            recorded_producers.add(event.get("producer_process_id"))
            key = (
                event["session_id"],
                int(event["epoch"]),
                event["producer_process_id"],
            )
            if key not in joined:
                fail(f"the session record {key} is not joined to any runtime session")
            # The application only records gains when its own selected candidate
            # is the frame the runtime actually adopted; otherwise the exact
            # gains are unprovable and the runtime trace is the source of truth.
            gains = event.get("gains") or []
            if gains and len(gains) != 2 * len(names):
                fail(
                    f"the external session recorded {len(gains)} gain rows, not two per joint"
                )
            for row in gains:
                if row["gain"] not in ("kp", "kd") or row["joint"] not in names:
                    fail(f"a gain row names {row['joint']}.{row['gain']}")
                if row["model"] != row["effective"]:
                    fail("this application overrode a gain of an external source")
        if recorded_producers != {id_late, id_a, id_c}:
            fail(
                "the sidecar does not distinguish the three external owners: "
                f"{recorded_producers} != {(id_late, id_a, id_c)}"
            )

    if failures:
        return 1
    print(
        "external_producer_test: refused (none) -> late join adopted -> refused "
        "(ambiguous) -> A adopted -> late join rejected -> A lost (Damping, no "
        "takeover) -> explicit B handover"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
