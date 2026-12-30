"""Supervise simulation_cpu without participating in its lockstep bridge."""

import json
import socket
import subprocess
import threading
import time
from dataclasses import dataclass, field


@dataclass
class _Report:
    state: str = "Starting"
    step: int = 0
    stop_proven: bool = False
    release_state: str = "Fixed"
    release_events: list = field(default_factory=list)
    release_event_drops: int = 0
    runtime_only: bool = False
    failure: str = ""
    physics_in_flight: bool = False


class NativeRunner:
    def __init__(self, binary, bootstrap, socket_path, ready, final_timeout=31):
        self._final_timeout = final_timeout
        self.command = [
            str(binary),
            "--bootstrap",
            str(bootstrap),
            "--socket",
            str(socket_path),
        ]
        self.ready = ready
        self.viewer = None
        self.coordinator = _Report()
        self._lock = threading.Lock()
        self._channel = None
        self._shutdown = False
        self._stop_deadline = None

    def request_shutdown(self):
        with self._lock:
            if not self._shutdown and self._stop_deadline is None:
                self._shutdown = True
                self._send(b"shutdown")

    def request_stop(self):
        with self._lock:
            if self._stop_deadline is None:
                self._stop_deadline = time.monotonic() + 1
                self._send(b"stop")

    def _send(self, command):
        # The child can exit between the owner's poll and this request. Only
        # its final packet and exit code establish the outcome, never a send.
        if self._channel is not None:
            try:
                self._channel.send(command)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def _receive(self, channel):
        final_deadline = None
        while True:
            if final_deadline is not None and time.monotonic() >= final_deadline:
                raise TimeoutError("simulation_cpu final status deadline")
            if (
                self._stop_deadline is not None
                and time.monotonic() >= self._stop_deadline
            ):
                raise TimeoutError("simulation_cpu forced stop deadline")
            try:
                packet = channel.recv(512 * 1024)
            except socket.timeout:
                continue
            if not packet:
                raise ValueError("simulation_cpu exited without final status")
            message = json.loads(packet)
            kind = message["kind"]
            if kind == "ready":
                self.coordinator.state = "Running"
                self.ready.set()
            elif kind == "runtime_only":
                self.coordinator.runtime_only = True
            elif kind == "closing":
                # SDK peers may exit before the final report arrives. This
                # suppresses forced stop, but is not itself a stop proof.
                self.coordinator.state = "Closed"
                if final_deadline is None:
                    final_deadline = time.monotonic() + self._final_timeout
            elif kind == "pose" and self.viewer is not None:
                try:
                    self.viewer.publish(
                        message["qpos"],
                        message["physics_step"],
                        message["released"],
                        message["completed_host_us"],
                    )
                except Exception as exc:
                    # A display failure must not interrupt the simulation.
                    self.viewer.state = "error"
                    self.viewer.error = str(exc)
            elif kind == "final":
                return _Report(**{key: message[key] for key in vars(self.coordinator)})
            else:
                raise ValueError(f"unexpected simulation_cpu status: {kind}")

    def run(self):
        try:
            channel, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            with channel, child:
                channel.settimeout(0.1)
                fd = child.fileno()
                process = subprocess.Popen(
                    self.command
                    + ["--status-fd", str(fd)]
                    + (["--viewer"] if self.viewer is not None else []),
                    pass_fds=(fd,),
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
                child.close()
                try:
                    with self._lock:
                        self._channel = channel
                        if self._stop_deadline is not None:
                            self._send(b"stop")
                        elif self._shutdown:
                            self._send(b"shutdown")
                    report = self._receive(channel)
                    code = process.wait(timeout=1)
                finally:
                    with self._lock:
                        self._channel = None
                    if process.poll() is None:
                        process.kill()
                        process.wait()
            vars(self.coordinator).update(vars(report))
            if (
                code == 0
                and self.ready.is_set()
                and report.state == "Closed"
                and report.stop_proven is True
                and report.physics_in_flight is False
                and not report.failure
            ):
                return 0
            if not report.failure:
                self.coordinator.failure = (
                    f"simulation_cpu unsuccessful completion (exit {code})"
                )
        except (
            OSError,
            ValueError,
            KeyError,
            TypeError,
            subprocess.SubprocessError,
        ) as exc:
            self.coordinator.failure = str(exc)
        self.coordinator.state = "Failed"
        self.coordinator.stop_proven = False
        return 1
