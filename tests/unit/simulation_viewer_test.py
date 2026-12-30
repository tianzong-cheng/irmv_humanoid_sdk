"""Display transport tests: standard library only, no renderer or GPU imports."""

import json
import os
import select
import socket
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from simulation.glfw_viewer import (
    GLFW_PRESS,
    GLFW_RELEASE,
    RATE_COLOR_NORMAL,
    RATE_COLOR_SLOW,
    RATE_STALE_US,
    RATE_UNKNOWN,
    ViewerInput,
    ViewerWindow,
    display_rate,
    rate_suffix,
)
from simulation.viewer import (
    APPLICATION_MODES,
    MAX_PACKET,
    CompletedRate,
    ViewerPublisher,
    decode,
    encode,
    receive_latest,
)


class RenderTimingTest(unittest.TestCase):
    def test_render_cap_keeps_input_live_and_skips_missed_frames(self):
        window = ViewerWindow.__new__(ViewerWindow)
        window.window = object()
        window.glfw = Mock()
        window.glfw.window_should_close.return_value = False
        window.glfw.get_framebuffer_size.return_value = (800, 600)
        window.input_stream = Mock()
        window._draw = Mock()
        with patch("simulation.glfw_viewer.time.monotonic") as clock:
            for ms in (0, 16, 33, 34, 200, 201):
                clock.return_value = ms / 1000
                self.assertTrue(window.render())
        self.assertEqual(window._draw.call_count, 3)
        self.assertEqual(window.glfw.swap_buffers.call_count, 3)
        self.assertEqual(window.glfw.poll_events.call_count, 6)
        self.assertGreaterEqual(window.input_stream.poll.call_count, 6)


class RecordingChannel:
    """Minimal nonblocking endpoint; records exactly what the viewer sent."""

    def __init__(self):
        self.packets = []
        self.timestamps = []
        self.closed = False
        self.ack = True

    def recv(self, _size):
        if not self.ack:
            raise BlockingIOError
        self.ack = False
        return b"\x01"

    def send(self, packet):
        if self.closed:
            raise OSError("endpoint closed")
        assert len(packet) == 10
        self.packets.append(packet[:2])
        self.timestamps.append(int.from_bytes(packet[2:], "little"))
        return len(packet)

    def shutdown(self, _how):
        pass

    def close(self):
        self.closed = True


class FailingChannel(RecordingChannel):
    def __init__(self):
        super().__init__()
        self.attempts = 0

    def send(self, _packet):
        self.attempts += 1
        raise BlockingIOError("no room")

    def close(self):
        self.closed = True


class ViewerTest(unittest.TestCase):
    def test_view_mode_travels_in_the_initialize_handshake(self):
        # The child decides the shadow pass from the handshake, so the flag must
        # survive the wire round trip and default to "keep the shadow".
        for no_shadow in (False, True):
            packet = encode(
                "initialize",
                "run",
                "asset",
                config={},
                physics_dt_us=1000,
                follow=False,
                no_shadow=no_shadow,
            )
            self.assertIs(decode(packet, "run", "asset")["no_shadow"], no_shadow)
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        self.assertFalse(publisher.no_shadow)
        self.assertTrue(
            ViewerPublisher({}, "run", "asset", 1000, no_shadow=True).no_shadow
        )

    def test_foreign_and_malformed_pose_never_admitted(self):
        good = encode(
            "pose",
            "run",
            "asset",
            qpos=[0.2, -0.4],
            physics_step=4,
            released=True,
            application_mode="Locomotion",
        )
        self.assertEqual(decode(good, "run", "asset", 2)["qpos"], [0.2, -0.4])
        for run, asset, nq in [
            ("other", "asset", 2),
            ("run", "other", 2),
            ("run", "asset", 3),
        ]:
            with self.assertRaises(ValueError):
                decode(good, run, asset, nq)
        value = json.loads(good)
        for change in [
            dict(qpos=[float("nan"), 0]),
            dict(qpos=[0] * 72),
            dict(physics_step=-1),
            dict(physics_step=True),
            dict(released=1),
            dict(application_mode=[]),
            dict(application_mode="Tracking"),
            dict(sim_rate=float("nan")),
            dict(sim_rate=-0.1),
            dict(sim_rate=True),
            dict(sim_host_us=-1),
            dict(sim_host_us=1.5),
        ]:
            with self.assertRaises(ValueError):
                decode(json.dumps(dict(value, **change)).encode(), "run", "asset", 2)
        with self.assertRaises(ValueError):
            decode(good[:-1], "run", "asset")
        with self.assertRaises(ValueError):
            decode(b" " * (MAX_PACKET + 1), "run", "asset")

    def test_latest_pose_arrives_after_saturation_without_more_physics(self):
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.setblocking(False)
        child.setblocking(False)
        parent.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2048)
        stale = encode(
            "pose",
            "run",
            "asset",
            qpos=[0, 0],
            physics_step=0,
            released=False,
            application_mode="Unknown",
        )
        while True:
            try:
                parent.send(stale)
            except BlockingIOError:
                break
        publisher.socket = parent
        publisher.state = "ready"
        try:
            for step in range(1000):
                publisher.publish([step, -0.4], step, step == 999)
            self.assertGreater(publisher.dropped, 0)
            publisher._start_sender()
            # No more publication or physics from this point. The final
            # completed pose must still replace the saturated stale backlog.
            deadline = time.monotonic() + 2
            latest = None
            while time.monotonic() < deadline:
                select.select([child], [], [], max(0, deadline - time.monotonic()))
                value = receive_latest(child, "run", "asset", 2, -1)
                if value is not None:
                    latest = value
                if latest and latest["physics_step"] == 999:
                    break
            self.assertIsNotNone(latest)
            self.assertEqual(latest["qpos"], [999, -0.4])
            self.assertTrue(latest["released"])
        finally:
            publisher.close()
            child.close()

    def test_application_mode_changes_without_another_physics_step(self):
        import contextlib
        import io

        from sim_launch import Experiment

        owner = Experiment("config", "runtime", "application")
        publisher = owner.viewer = ViewerPublisher({}, "run", "asset", 1000)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.setblocking(False)
        child.setblocking(False)
        publisher.socket = parent
        publisher.state = "ready"

        def receive(last_step):
            self.assertTrue(select.select([child], [], [], 1)[0])
            return receive_latest(child, "run", "asset", 2, last_step)

        try:
            publisher.publish((0.2, -0.4), 4, False)
            publisher._start_sender()
            self.assertEqual(receive(-1)["application_mode"], "Unknown")
            with contextlib.redirect_stdout(io.StringIO()):
                owner.application_output = io.StringIO(
                    "x" * (8192 - len("[application] behavior=Re") - 1)
                    + "\n[application] behavior=Ready runtime=Tracking\n"
                )
                owner._mirror_application_output()
                owner._mirror_application_output()
            current = receive(4)
            self.assertEqual(current["application_mode"], "Ready")
            self.assertEqual(current["physics_step"], 4)
            self.assertEqual(current["qpos"], [0.2, -0.4])
            self.assertFalse(current["released"])
        finally:
            publisher.close()
            child.close()

    def test_owner_eof_retires_display_without_waiting_for_physics(self):
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        child.setblocking(False)
        try:
            parent.close()
            self.assertTrue(select.select([child], [], [], 1)[0])
            with self.assertRaises(EOFError):
                receive_latest(child, "run", "asset", 2, 99)
        finally:
            child.close()

    def test_newest_packet_wins_over_reordered_backlog(self):
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        child.setblocking(False)
        try:
            for step in (2, 7, 4):
                parent.send(
                    encode(
                        "pose",
                        "run",
                        "asset",
                        qpos=[step, 0],
                        physics_step=step,
                        released=False,
                        application_mode="Standby",
                    )
                )
            self.assertEqual(
                receive_latest(child, "run", "asset", 2, 1)["physics_step"], 7
            )
        finally:
            parent.close()
            child.close()

    def test_publish_binds_sample_without_serialising_on_worker(self):
        import simulation.viewer as module

        publisher = ViewerPublisher({}, "run", "asset", 1000)
        publisher.state = "ready"
        calls = []
        original = module.encode
        module.encode = lambda *a, **k: calls.append(a) or original(*a, **k)
        try:
            publisher.publish((0.1, 0.2), 3, False, 3_000)
            # Worker path: only the immutable slot is bound, no JSON work.
            self.assertEqual(calls, [])
            self.assertEqual(publisher.pending[:4], (3, (0.1, 0.2), False, 3_000))
            self.assertIsNone(publisher.pending[4])
            self.assertEqual(publisher.dropped, 0)
            publisher.publish((0.3, 0.4), 4, True, 4_000)
            self.assertEqual(calls, [])
            self.assertEqual(publisher.pending[:4], (4, (0.3, 0.4), True, 4_000))
            self.assertEqual(publisher.dropped, 1)
        finally:
            module.encode = original
            publisher.close()

    def test_display_failure_retires_publication(self):
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.setblocking(False)
        publisher.socket = parent
        publisher.state = "ready"
        try:
            child.send(encode("error", "run", "asset", reason="render failure"))
            self.assertEqual(publisher.status()["state"], "error")
            publisher.publish([0.2], 2, False)
            self.assertFalse(publisher.pending)
            self.assertEqual(publisher.sent, 0)
        finally:
            publisher.close()
            child.close()

    def test_confirmed_clean_close_clears_transport_close_race(self):
        import subprocess

        process = subprocess.Popen([sys.executable, "-c", "pass"])
        self.assertEqual(process.wait(timeout=2), 0)
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.setblocking(False)
        publisher.socket = parent
        publisher.process = process
        publisher.state = "error"
        publisher.error = "Broken pipe"
        try:
            child.send(encode("closed", "run", "asset"))
            status = publisher.status()
            self.assertEqual(status["state"], "closed")
            self.assertEqual(status["error"], "")
            self.assertEqual(status["exit_code"], 0)
        finally:
            publisher.close()
            child.close()

    def test_eof_before_failed_process_exit_is_not_clean_closure(self):
        import os
        import subprocess

        reader, writer = os.pipe()
        process = subprocess.Popen(
            [
                sys.executable,
                "-c",
                "import os,sys;os.read(int(sys.argv[1]),1);sys.exit(7)",
                str(reader),
            ],
            pass_fds=(reader,),
        )
        os.close(reader)
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.setblocking(False)
        publisher.socket = parent
        publisher.process = process
        publisher.state = "ready"
        child.close()
        try:
            self.assertIsNone(process.poll())
            self.assertNotEqual(publisher.status()["state"], "closed")
            os.write(writer, b"x")
            self.assertEqual(process.wait(timeout=2), 7)
            status = publisher.status()
            self.assertEqual(status["state"], "error")
            self.assertIn("7", status["error"])
        finally:
            os.close(writer)
            publisher.close()

    def test_viewer_input_configuration_travels_in_initialize_handshake(self):
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        self.assertIsNone(publisher.input_fd)
        self.assertEqual(tuple(publisher.input_bindings), ())
        packet = encode(
            "initialize",
            "run",
            "asset",
            config={},
            physics_dt_us=1000,
            follow=False,
            no_shadow=False,
            input_bindings=["w", "A", " "],
        )
        self.assertEqual(
            decode(packet, "run", "asset")["input_bindings"], ["w", "A", " "]
        )

    def test_input_fd_is_inherited_and_named_on_child_command_line(self):
        import simulation.viewer as module

        publisher = ViewerPublisher({}, "run", "asset", 1000)
        read_fd, write_fd = os.pipe()
        captured = {}

        class Stop(Exception):
            pass

        def fake_popen(args, **kwargs):
            captured["args"] = args
            captured["pass_fds"] = kwargs["pass_fds"]
            raise Stop()

        original = module.subprocess.Popen
        module.subprocess.Popen = fake_popen
        try:
            publisher.input_fd = read_fd
            with self.assertRaises(Stop):
                publisher.start(0.1)
        finally:
            module.subprocess.Popen = original
            os.close(read_fd)
            os.close(write_fd)
        index = captured["args"].index("--input-fd")
        self.assertEqual(captured["args"][index + 1], str(read_fd))
        self.assertIn(read_fd, captured["pass_fds"])


class CompletedRateTest(unittest.TestCase):
    """Completed-step rate: host time of completion over a rolling window."""

    def test_neutral_window_reports_one_when_sim_matches_host(self):
        rate = CompletedRate(1000)
        for step in range(2001):
            rate.observe(step, step * 1000)
        ratio = rate.ratio()
        self.assertIsNotNone(ratio)
        self.assertAlmostEqual(ratio, 1.0, places=3)

    def test_window_is_incomplete_until_two_seconds_of_completions(self):
        rate = CompletedRate(1000)
        self.assertIsNone(rate.ratio())
        for step in range(1999):
            rate.observe(step, step * 1000)
        self.assertIsNone(rate.ratio())
        rate.observe(1999, 1_999_000)
        self.assertIsNone(rate.ratio())
        rate.observe(2000, 2_000_000)
        self.assertAlmostEqual(rate.ratio(), 1.0, places=3)

    def test_seventy_percent_window_measures_slow_completion(self):
        rate = CompletedRate(1000)
        for step in range(2100):
            rate.observe(step, step * 1429)
        ratio = rate.ratio()
        self.assertIsNotNone(ratio)
        self.assertAlmostEqual(ratio, 0.70, delta=0.01)

    def test_duplicate_or_reordered_completion_is_not_a_new_sample(self):
        rate = CompletedRate(1000)
        for step in range(3000):
            rate.observe(step, step * 1000)
        measured = rate.ratio()
        self.assertAlmostEqual(measured, 1.0, places=3)
        rate.observe(2999, 9_000_000)
        rate.observe(2998, 9_000_000)
        self.assertEqual(rate.ratio(), measured)

    def test_completion_gap_of_exactly_one_window_restarts(self):
        rate = CompletedRate(1000)
        for step in range(3001):
            rate.observe(step, step * 1000)
        self.assertAlmostEqual(rate.ratio(), 1.0, places=3)
        resumed = 3000 * 1000 + 2_000_000
        rate.observe(3001, resumed)
        # Exactly one window of no completions is a pause, not a 0.0005x run.
        self.assertIsNone(rate.ratio())
        for step in range(3002, 5002):
            rate.observe(step, resumed + (step - 3001) * 1000)
        self.assertAlmostEqual(rate.ratio(), 1.0, places=3)

    def test_pause_gap_restarts_the_window_instead_of_reporting_slow(self):
        rate = CompletedRate(1000)
        for step in range(3000):
            rate.observe(step, step * 1000)
        self.assertAlmostEqual(rate.ratio(), 1.0, places=3)
        resumed = 3000 * 1000 + 5_000_000
        rate.observe(3000, resumed)
        self.assertIsNone(rate.ratio())
        for step in range(3001, 5001):
            rate.observe(step, resumed + (step - 3000) * 1000)
        self.assertAlmostEqual(rate.ratio(), 1.0, places=3)

    def test_reading_the_ratio_never_changes_the_measurement(self):
        measured_only, observed_each_step = CompletedRate(1000), CompletedRate(1000)
        for step in range(3000):
            measured_only.observe(step, step * 1000)
            observed_each_step.observe(step, step * 1000)
            observed_each_step.ratio()
        self.assertEqual(measured_only.ratio(), observed_each_step.ratio())

    def test_only_ratios_below_eighty_percent_are_red(self):
        self.assertEqual(display_rate(0.80, 0), ("0.80x", RATE_COLOR_NORMAL))
        self.assertEqual(display_rate(0.799, 0), ("0.80x", RATE_COLOR_SLOW))
        self.assertEqual(display_rate(1.0, 0), ("1.00x", RATE_COLOR_NORMAL))
        self.assertEqual(display_rate(0.70, 0), ("0.70x", RATE_COLOR_SLOW))

    def test_stale_cutoff_is_inclusive_even_for_a_slow_ratio(self):
        self.assertEqual(
            display_rate(0.70, RATE_STALE_US), (RATE_UNKNOWN, RATE_COLOR_NORMAL)
        )
        self.assertEqual(
            display_rate(0.70, RATE_STALE_US - 1), ("0.70x", RATE_COLOR_SLOW)
        )

    def test_unstamped_first_frame_still_has_a_placeholder(self):
        self.assertEqual(rate_suffix(None, None, 0), (RATE_UNKNOWN, RATE_COLOR_NORMAL))
        self.assertEqual(rate_suffix(1.0, None, 0), (RATE_UNKNOWN, RATE_COLOR_NORMAL))
        self.assertEqual(
            rate_suffix(0.70, 1_000, 1_000 + RATE_STALE_US),
            (RATE_UNKNOWN, RATE_COLOR_NORMAL),
        )

    def test_insufficient_or_stale_measurement_shows_placeholder(self):
        rate = CompletedRate(1000)
        for step in range(1000):
            rate.observe(step, step * 1000)
        self.assertIsNone(rate.ratio())
        self.assertEqual(
            display_rate(rate.ratio(), 0), (RATE_UNKNOWN, RATE_COLOR_NORMAL)
        )
        self.assertEqual(
            display_rate(0.70, RATE_STALE_US + 1),
            (RATE_UNKNOWN, RATE_COLOR_NORMAL),
        )
        self.assertEqual(
            display_rate(0.70, RATE_STALE_US - 1), ("0.70x", RATE_COLOR_SLOW)
        )

    def test_published_sample_binds_completion_stamp_and_rate(self):
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        publisher.state = "ready"
        try:
            for step in range(3000):
                publisher.publish([0.0, 0.0], step, False, step * 1000)
            # Display slots were overwritten; every completion still counted.
            self.assertGreater(publisher.dropped, 0)
            step, qpos, released, host_us, ratio = publisher.pending
            self.assertEqual(
                (step, qpos, released, host_us), (2999, (0.0, 0.0), False, 2_999_000)
            )
            self.assertAlmostEqual(ratio, 1.0, places=3)
            # A duplicate step cannot count as another completion.
            publisher.publish([1.0, 1.0], 2999, True, 9_000_000)
            self.assertEqual(publisher.pending[1], (0.0, 0.0))
            self.assertEqual(publisher.pending[3], 2_999_000)
        finally:
            publisher.close()

    def test_publisher_stamps_completion_when_engine_does_not(self):
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        publisher.state = "ready"
        try:
            before = time.monotonic_ns() // 1000
            publisher.publish([0.0], 1, False)
            after = time.monotonic_ns() // 1000
            self.assertGreaterEqual(publisher.pending[3], before)
            self.assertLessEqual(publisher.pending[3], after)
            self.assertIsNone(publisher.pending[4])
        finally:
            publisher.close()

    def test_display_packet_carries_rate_with_its_source_stamp(self):
        publisher = ViewerPublisher({}, "run", "asset", 1000)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        parent.setblocking(False)
        child.setblocking(False)
        publisher.socket = parent
        publisher.state = "ready"
        try:
            for step in range(3000):
                publisher.publish([0.0, 0.0], step, False, step * 1000)
            publisher._start_sender()
            self.assertTrue(select.select([child], [], [], 1)[0])
            value = receive_latest(child, "run", "asset", 2, -1)
            self.assertEqual(value["physics_step"], 2999)
            self.assertEqual(value["sim_host_us"], 2_999_000)
            self.assertAlmostEqual(value["sim_rate"], 1.0, places=3)
        finally:
            publisher.close()
            child.close()

    def test_external_application_mode_is_displayed(self):
        self.assertIn("External", APPLICATION_MODES)
        packet = encode(
            "pose",
            "run",
            "asset",
            qpos=[0.0],
            physics_step=1,
            released=False,
            application_mode="External",
            sim_rate=None,
            sim_host_us=1000,
        )
        value = decode(packet, "run", "asset", 1)
        self.assertEqual(value["application_mode"], "External")
        self.assertIsNone(value["sim_rate"])
        self.assertEqual(value["sim_host_us"], 1000)


class GlfwViewerInputTest(unittest.TestCase):
    def press(self, viewer, scan, char, mods=0):
        viewer.key_event(scan, GLFW_PRESS, mods)
        viewer.text_event(ord(char))

    def start(self, channel, bindings, clock=lambda: 123.5):
        viewer = ViewerInput(channel, bindings, clock)
        viewer.poll()
        self.assertEqual(channel.packets, [b"H\0"])
        channel.packets.clear()
        channel.timestamps.clear()
        return viewer

    def test_waits_for_reader_and_discards_pre_start_keys(self):
        channel = RecordingChannel()
        channel.ack = False
        now = [100.0]
        viewer = ViewerInput(channel, ["w"], clock=lambda: now[0])
        for _ in range(1000):
            now[0] += 0.03
            viewer.poll()
        self.press(viewer, 13, "w")
        self.assertEqual(channel.packets, [])
        channel.ack = True
        viewer.poll()
        viewer.key_event(13, GLFW_RELEASE, 0)
        self.press(viewer, 13, "w")
        self.assertEqual(channel.packets, [b"H\0", b"Pw"])

    def test_layout_translated_ascii_and_release_preserve_sender_time(self):
        channel = RecordingChannel()
        viewer = self.start(channel, "wW 2")
        for scan, char, mods in ((13, "W", 1), (20, " ", 0), (19, "2", 1)):
            self.press(viewer, scan, char, mods)
            viewer.key_event(scan, GLFW_RELEASE, 0)
        self.press(viewer, 19, "é")
        self.assertEqual(channel.packets, [b"PW", b"RW", b"P ", b"R ", b"P2", b"R2"])
        self.assertEqual(channel.timestamps, [123_500_000] * 6)

    def test_repeat_chords_and_alias_key_do_not_strand_intent(self):
        channel = RecordingChannel()
        viewer = self.start(channel, "w")
        for mod in (2, 4, 8):
            self.press(viewer, 13, "w", mod)
        self.assertEqual(channel.packets, [])
        self.press(viewer, 13, "w")
        viewer.key_event(13, 2, 0)  # GLFW_REPEAT
        viewer.text_event(ord("w"))
        self.press(viewer, 30, "w")
        viewer.key_event(13, GLFW_RELEASE, 2)
        self.assertEqual(channel.packets, [b"Pw"])
        viewer.key_event(30, GLFW_RELEASE, 0)
        self.assertEqual(channel.packets, [b"Pw", b"Rw"])

    def test_focus_loss_revokes_held_keys_and_heartbeat_continues(self):
        channel = RecordingChannel()
        now = [100.0]
        viewer = self.start(channel, "wa", clock=lambda: now[0])
        self.press(viewer, 13, "w")
        viewer.focus_event(False)
        viewer.key_event(13, GLFW_RELEASE, 0)
        self.press(viewer, 19, "a")
        now[0] += 0.029
        viewer.poll()
        self.assertEqual(channel.packets, [b"Pw", b"B\0"])
        now[0] += 0.002
        viewer.poll()
        viewer.focus_event(True)
        self.press(viewer, 13, "w")
        self.assertEqual(channel.packets, [b"Pw", b"B\0", b"H\0", b"Pw"])

    def test_endpoint_failure_and_exit_stop_writes(self):
        channel = FailingChannel()
        viewer = ViewerInput(channel, "w")
        viewer.poll()
        self.assertTrue(channel.closed)
        self.press(viewer, 13, "w")
        viewer.poll()
        self.assertEqual(channel.attempts, 1)

        channel = RecordingChannel()
        viewer = self.start(channel, "w")
        self.press(viewer, 13, "w")
        viewer.close()
        viewer.key_event(13, GLFW_RELEASE, 0)
        self.assertTrue(channel.closed)
        self.assertEqual(channel.packets, [b"Pw"])


if __name__ == "__main__":
    unittest.main()
