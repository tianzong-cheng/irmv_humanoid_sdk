#!/usr/bin/env python3
"""HTTP, bridge and layout acceptance of the local experiment web service.

The records are minimal, valid runs written by the test itself: a runtime run
with an empty committed chunk index and an application run with a JSONL tail.
The bridge then reads them through its public protocol, so the service is tested
against the same bytes a real recorder leaves behind.
"""

from __future__ import annotations

import argparse
import http.client
import json
import os
import select
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.error
import urllib.request
from http.cookiejar import CookieJar
from pathlib import Path
from stat import S_IMODE

SOURCE_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SOURCE_ROOT))

from tools.experiment_web.bridge import BridgePool  # noqa: E402
from tools.experiment_web.catalog import CatalogCache  # noqa: E402
from tools.experiment_web.live_store import LiveReceiver, LiveStore  # noqa: E402

READER: Path | None = None


class CatalogCacheTest(unittest.TestCase):
    def test_reuses_until_a_run_directory_or_file_changes(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            run = root / "run_a"
            run.mkdir()
            (run / "meta.json").write_text("{}", encoding="utf-8")
            queries = []

            def query(request: dict) -> dict:
                queries.append(request)
                return {"ok": True, "runs": [{"run_id": "run_a", "name": "run_a"}]}

            cache = CatalogCache(root, query)
            self.assertEqual(cache.snapshot()["runs"][0]["run_id"], "run_a")
            cache.snapshot()
            self.assertEqual(len(queries), 1)
            (run / "index.json").write_text("{}", encoding="utf-8")
            cache.snapshot()
            self.assertEqual(len(queries), 2)
            (run / "meta.json").write_text('{"changed":true}', encoding="utf-8")
            cache.snapshot()
            self.assertEqual(len(queries), 3)
            added = root / "run_b"
            added.mkdir()
            (added / "meta.json").write_text("{}", encoding="utf-8")
            cache.snapshot()
            self.assertEqual(len(queries), 4)
            (added / "meta.json").unlink()
            added.rmdir()
            cache.snapshot()
            self.assertEqual(len(queries), 5)


class LiveSocketPermissionsTest(unittest.TestCase):
    def test_robot_receiver_grants_group_access_only_when_requested(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "live.sock"
            for group_writable, expected_mode in ((False, 0o600), (True, 0o660)):
                with self.subTest(group_writable=group_writable):
                    receiver = LiveReceiver(
                        LiveStore(root), path, group_writable=group_writable
                    )
                    try:
                        self.assertEqual(S_IMODE(path.stat().st_mode), expected_mode)
                    finally:
                        receiver.close()
                    self.assertFalse(path.exists())


def runtime_run(
    root: Path,
    name: str,
    boot_id: str = "boot-one",
    backend: str = "fake",
    joints: list[str] | None = None,
    imu_frame: str = "unknown",
) -> Path:
    directory = root / name
    directory.mkdir()
    joint_names = joints or ["left_hip", "right_hip"]
    metadata = {
        "schema_version": 4,
        "config_id": "a" * 64,
        "layout_id": "b" * 64,
        "backend": backend,
        "control_hz": 500.0,
        "sample_hz": 100,
        "joint_count": len(joint_names),
        "joints": joint_names,
        "sdk_git_sha": "server-test-sha",
        "clock": {
            "clock": "linux_clock_monotonic",
            "boot_id": boot_id,
            "available": True,
        },
        "units": {"position": "rad", "velocity": "rad_s", "torque": "Nm"},
        "imu": {
            "orientation_rpy": {
                "order": "roll,pitch,yaw",
                "unit": "rad",
                "axis_frame": imu_frame,
            }
        },
    }
    index = {
        "schema_version": 4,
        "complete": True,
        "chunks": [],
        "gaps": [],
        "faults": {"complete": True, "losses": []},
    }
    (directory / "meta.json").write_text(json.dumps(metadata), encoding="utf-8")
    (directory / "index.json").write_text(json.dumps(index), encoding="utf-8")
    (directory / "sessions.json").write_text(
        json.dumps(
            [
                {
                    "schema_version": 4,
                    "runtime_id": "11" * 16,
                    "session_id": "22" * 16,
                    "producer_id": "33" * 16,
                    "epoch": 1,
                    "stamp_us": 1000,
                    "state_seq": 10,
                }
            ]
        ),
        encoding="utf-8",
    )
    (directory / "faults.jsonl").write_text("", encoding="utf-8")
    return directory


def application_run(
    root: Path, name: str, boot_id: str = "boot-one", with_stream: bool = True
) -> Path:
    directory = root / name
    directory.mkdir()
    metadata = {
        "schema": "irmv.application_velocity",
        "version": 1,
        "sdk_git_sha": "server-test-sha",
        "application_config_id": "c" * 64,
        "config_id": "a" * 64,
        "layout_id": "b" * 64,
        "joint_count": 2,
        "sample_hz": 100,
        "source": "local",
        "clock": {
            "clock": "linux_clock_monotonic",
            "boot_id": boot_id,
            "available": True,
        },
        "units": {"forward": "m_s", "lateral": "m_s", "yaw": "rad_s"},
        "model": {"status": "loaded", "name": "policy.onnx"},
    }
    index = {
        "schema": "irmv.application_velocity",
        "version": 1,
        "complete": True,
        "losses": [],
    }
    (directory / "meta.json").write_text(json.dumps(metadata), encoding="utf-8")
    (directory / "index.json").write_text(json.dumps(index), encoding="utf-8")
    if with_stream:
        lines = []
        for seq, (stamp, forward) in enumerate(((1000, 0.1), (2000, 0.2))):
            lines.append(
                json.dumps(
                    {
                        "schema": "irmv.application_velocity",
                        "version": 1,
                        "host_us": stamp,
                        "stamp_us": stamp,
                        "sample_seq": f"{seq:016x}",
                        "identity_known": True,
                        "runtime_id": "11" * 16,
                        "session_id": "22" * 16,
                        "latest_state_seq": f"{seq + 10:016x}",
                        "forward": forward,
                        "lateral": -0.2,
                        "yaw": 0.3,
                    }
                )
            )
        (directory / "velocity.jsonl").write_text(
            "\n".join(lines) + "\n", encoding="utf-8"
        )
    return directory


def layout(name: str = "compare") -> dict:
    return {
        "version": 1,
        "name": name,
        "dock": {"type": "leaf", "chartId": "c1"},
        "charts": [
            {
                "id": "c1",
                "title": "q",
                "curves": [{"signalId": "runtime/left_hip/q", "axisId": "a1"}],
                "axes": [{"id": "a1", "quantity": "joint_position", "unit": "rad"}],
            }
        ],
    }


def start_server(
    reader: Path,
    records_root: Path,
    data_dir: Path,
    assets: Path,
    config: Path | None = None,
    simulation: Path | None = None,
) -> tuple[subprocess.Popen, str]:
    environment = dict(os.environ)
    environment["PYTHONPATH"] = str(SOURCE_ROOT)
    command = [
        sys.executable,
        "-m",
        "tools.experiment_web",
        "--records-root",
        str(records_root),
        "--data-dir",
        str(data_dir),
        "--reader",
        str(reader),
        "--assets",
        str(assets),
        "--port",
        "0",
    ]
    if config is not None:
        command += ["--config", str(config)]
    if simulation is not None:
        command += ["--simulation", str(simulation)]
    process = subprocess.Popen(
        command,
        cwd=str(SOURCE_ROOT),
        env=environment,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    assert process.stdout is not None
    ready, _, _ = select.select([process.stdout], [], [], 10.0)
    if not ready:
        process.kill()
        raise AssertionError("the web service did not print its URL")
    line = process.stdout.readline().strip()
    if not line.startswith("http://127.0.0.1:"):
        process.kill()
        raise AssertionError(f"unexpected service output: {line!r}")
    return process, line


def stop_server(process: subprocess.Popen) -> None:
    process.terminate()
    try:
        process.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5.0)
    for stream in (process.stdout, process.stderr):
        if stream is not None:
            stream.close()


def opener() -> urllib.request.OpenerDirector:
    return urllib.request.build_opener(urllib.request.HTTPCookieProcessor(CookieJar()))


def _decode(payload: bytes) -> object:
    try:
        return json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return payload.decode("utf-8", errors="replace")


def call(
    http: urllib.request.OpenerDirector,
    method: str,
    url: str,
    body: dict | None = None,
    headers: dict | None = None,
) -> tuple[int, object]:
    data = None
    actual_headers = dict(headers or {})
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        actual_headers.setdefault("Content-Type", "application/json")
    request = urllib.request.Request(
        url, data=data, method=method, headers=actual_headers
    )
    try:
        with http.open(request, timeout=10.0) as response:
            return response.status, _decode(response.read())
    except urllib.error.HTTPError as error:
        return error.code, _decode(error.read())


class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        assert READER is not None
        cls.temp = tempfile.TemporaryDirectory()
        cls.base = Path(cls.temp.name)
        cls.records = cls.base / "records"
        cls.records.mkdir()
        cls.data = cls.base / "data"
        cls.assets = cls.base / "assets"
        cls.assets.mkdir()
        (cls.assets / "index.html").write_text(
            "<html>workbench</html>", encoding="utf-8"
        )
        (cls.assets / "styles.css").write_text("body{}", encoding="utf-8")
        cls.runtime = runtime_run(cls.records, "run_0001")
        cls.application = application_run(cls.records, "app_run_0001")
        cls.missing_application = application_run(
            cls.records, "app_run_0002", with_stream=False
        )
        cls.process, cls.url = start_server(READER, cls.records, cls.data, cls.assets)
        cls.http = opener()
        status, _ = call(cls.http, "GET", cls.url)
        assert status == 200

    @classmethod
    def tearDownClass(cls) -> None:
        stop_server(cls.process)
        cls.temp.cleanup()

    def catalog(self) -> dict:
        status, body = call(self.http, "GET", f"{self.url}api/runs")
        self.assertEqual(status, 200)
        self.assertTrue(body["ok"])
        return body

    def test_static_and_bootstrap_cookie(self) -> None:
        fresh = opener()
        status, body = call(fresh, "GET", self.url)
        self.assertEqual(status, 200)
        status, body = call(fresh, "GET", f"{self.url}api/runs")
        self.assertEqual(status, 200)

    def test_idle_browser_connections_do_not_block_new_page_resources(self) -> None:
        connections = []
        try:
            for _ in range(8):
                connection = http.client.HTTPConnection(
                    self.url.removeprefix("http://").rstrip("/"), timeout=3
                )
                connections.append(connection)
                connection.request("GET", "/")
                response = connection.getresponse()
                self.assertEqual(response.status, 200)
                response.read()
            status, _ = call(opener(), "GET", f"{self.url}styles.css")
            self.assertEqual(status, 200)
        finally:
            for connection in connections:
                connection.close()

    def test_api_without_cookie_is_unauthorized(self) -> None:
        fresh = opener()
        status, body = call(fresh, "GET", f"{self.url}api/runs")
        self.assertEqual(status, 401)
        self.assertFalse(body["ok"])

    def test_catalog_and_pagination(self) -> None:
        catalog = self.catalog()
        names = {run["name"] for run in catalog["runs"]}
        self.assertIn("run_0001", names)
        self.assertIn("app_run_0001", names)
        self.assertIn("run_0001", {run["run_id"] for run in catalog["runs"]})
        status, first = call(self.http, "GET", f"{self.url}api/runs?limit=1")
        self.assertEqual(status, 200)
        self.assertEqual(len(first["runs"]), 1)
        self.assertIn("continuation", first)
        status, second = call(
            self.http,
            "GET",
            f"{self.url}api/runs?limit=1&continuation={first['continuation']}",
        )
        self.assertEqual(status, 200)
        self.assertNotEqual(first["runs"][0]["run_id"], second["runs"][0]["run_id"])

    def test_describe_range_cursor_and_matching_app(self) -> None:
        catalog = self.catalog()
        runtime = next(run for run in catalog["runs"] if run["name"] == "run_0001")
        application = next(
            run for run in catalog["runs"] if run["name"] == "app_run_0001"
        )
        status, described = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{runtime['run_id']}/describe",
        )
        self.assertEqual(status, 200)
        self.assertTrue(described["ok"])
        self.assertEqual(described["context"]["kind"], "runtime")
        status, range_reply = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{runtime['run_id']}/range"
            f"?signal_ids=runtime%2Fleft_hip%2Fq&begin_us=0&end_us=5000&pixel_width=10",
        )
        self.assertEqual(status, 200)
        self.assertTrue(range_reply["ok"])
        self.assertEqual(range_reply["series"][0]["points"], [])
        status, app_range = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{runtime['run_id']}/range"
            f"?app_run_id={application['run_id']}"
            "&signal_ids=application%2F%2Fforward"
            "&begin_us=0&end_us=3000&pixel_width=10",
        )
        self.assertEqual(status, 200)
        self.assertEqual(len(app_range["series"][0]["points"]), 2)
        status, cursor = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{runtime['run_id']}/cursor"
            f"?app_run_id={application['run_id']}"
            "&signal_ids=application%2F%2Fforward&cursor_us=2500",
        )
        self.assertEqual(status, 200)
        self.assertEqual(cursor["series"][0]["value"], 0.2)

    def test_applications_endpoint_matches_once(self) -> None:
        status, body = call(
            self.http, "GET", f"{self.url}api/runs/run_0001/applications"
        )
        self.assertEqual(status, 200)
        self.assertTrue(body["ok"])
        self.assertEqual(
            [match["run_id"] for match in body["matches"]], ["app_run_0001"]
        )
        self.assertTrue(body["matches"][0]["association"]["ok"])
        self.assertTrue(body["unavailable"])

    def test_missing_application_stream_is_an_error(self) -> None:
        catalog = self.catalog()
        missing = next(run for run in catalog["runs"] if run["name"] == "app_run_0002")
        status, described = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{missing['run_id']}/describe",
        )
        self.assertEqual(status, 200)
        self.assertFalse(described["ok"])
        self.assertIn("cannot open", described["error"])

    def test_refuses_a_non_loopback_host_header(self) -> None:
        host = urllib.parse.urlsplit(self.url).netloc
        status, body = call(
            self.http,
            "GET",
            f"{self.url}api/runs",
            headers={"Host": f"evil.example:{host.split(':')[-1]}"},
        )
        self.assertEqual(status, 403)
        self.assertFalse(body["ok"])

    def test_malformed_range_time_is_a_400_not_a_widened_query(self) -> None:
        catalog = self.catalog()
        runtime = next(run for run in catalog["runs"] if run["name"] == "run_0001")
        status, body = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{runtime['run_id']}/range"
            "?signal_ids=runtime%2Fleft_hip%2Fq&begin_us=abc&end_us=5000",
        )
        self.assertEqual(status, 400)
        self.assertFalse(body["ok"])
        self.assertIn("begin_us", body["error"])

    def test_refuses_path_shaped_ids(self) -> None:
        status, body = call(
            self.http, "GET", f"{self.url}api/runs/..%2Foutside/describe"
        )
        self.assertEqual(status, 400)
        self.assertFalse(body["ok"])
        status, body = call(self.http, "GET", f"{self.url}api/runs/2e2e/describe")
        self.assertEqual(status, 200)
        self.assertFalse(body["ok"])
        self.assertIn("unknown run_id", body["error"])

    def test_layout_round_trip_and_validation(self) -> None:
        origin = {"Origin": self.url.rstrip("/")}
        status, created = call(
            self.http,
            "POST",
            f"{self.url}api/layouts",
            body=layout(),
            headers=origin,
        )
        self.assertEqual(status, 201)
        layout_id = created["id"]
        status, loaded = call(self.http, "GET", f"{self.url}api/layouts/{layout_id}")
        self.assertEqual(status, 200)
        self.assertEqual(loaded["layout"]["dock"], layout()["dock"])
        self.assertEqual(loaded["layout"]["version"], 1)
        status, listed = call(self.http, "GET", f"{self.url}api/layouts")
        self.assertEqual(status, 200)
        self.assertEqual(listed["layouts"][0]["id"], layout_id)
        updated = layout("renamed")
        status, _ = call(
            self.http,
            "PUT",
            f"{self.url}api/layouts/{layout_id}",
            body=updated,
            headers=origin,
        )
        self.assertEqual(status, 200)
        status, loaded = call(self.http, "GET", f"{self.url}api/layouts/{layout_id}")
        self.assertEqual(loaded["layout"]["name"], "renamed")
        status, _ = call(
            self.http, "DELETE", f"{self.url}api/layouts/{layout_id}", headers=origin
        )
        self.assertEqual(status, 200)
        status, _ = call(self.http, "GET", f"{self.url}api/layouts/{layout_id}")
        self.assertEqual(status, 404)

    def test_layout_write_requires_origin_and_json(self) -> None:
        status, body = call(self.http, "POST", f"{self.url}api/layouts", body=layout())
        self.assertEqual(status, 403)
        self.assertFalse(body["ok"])
        status, body = call(
            self.http,
            "POST",
            f"{self.url}api/layouts",
            body=layout(),
            headers={"Origin": self.url.rstrip("/"), "Content-Type": "text/plain"},
        )
        self.assertEqual(status, 415)
        status, body = call(
            self.http,
            "PUT",
            f"{self.url}api/layouts/not-an-id",
            body=layout(),
            headers={"Origin": self.url.rstrip("/")},
        )
        self.assertEqual(status, 400)

    def test_invalid_layout_is_refused(self) -> None:
        document = layout()
        document["dock"] = {
            "type": "split",
            "direction": "row",
            "ratio": 0.99,
            "first": {"type": "empty"},
            "second": {"type": "empty"},
        }
        status, body = call(
            self.http,
            "POST",
            f"{self.url}api/layouts",
            body=document,
            headers={"Origin": self.url.rstrip("/")},
        )
        self.assertEqual(status, 400)
        self.assertFalse(body["ok"])

    def test_events_missing_fault_file_is_an_error(self) -> None:
        catalog = self.catalog()
        runtime = next(run for run in catalog["runs"] if run["name"] == "run_0001")
        (self.runtime / "faults.jsonl").unlink()
        try:
            status, body = call(
                self.http,
                "GET",
                f"{self.url}api/runs/{runtime['run_id']}/events?begin_us=0",
            )
            self.assertEqual(status, 200)
            self.assertFalse(body["ok"])
            self.assertIn("cannot find", body["error"])
        finally:
            (self.runtime / "faults.jsonl").write_text("", encoding="utf-8")


class BridgeFailureTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.base = Path(self.temp.name)
        self.records = self.base / "records"
        self.records.mkdir()
        self.assets = self.base / "assets"
        self.assets.mkdir()
        (self.assets / "index.html").write_text("ok", encoding="utf-8")
        self.data = self.base / "data"

    def tearDown(self) -> None:
        self.temp.cleanup()

    def fake_reader(self, body: str) -> Path:
        script = self.base / "fake_reader.py"
        script.write_text(body, encoding="utf-8")
        script.chmod(0o755)
        return script

    def test_invalid_json_from_reader_carries_the_request_id(self) -> None:
        reader = self.fake_reader(
            "#!/usr/bin/env python3\n"
            "import sys\n"
            "for line in sys.stdin:\n"
            "    print('this is not json', flush=True)\n"
        )
        process, url = start_server(reader, self.records, self.data, self.assets)
        try:
            http = opener()
            call(http, "GET", url)
            status, body = call(http, "GET", f"{url}api/runs")
            self.assertEqual(status, 502)
            self.assertFalse(body["ok"])
            self.assertTrue(body["request_id"])
            self.assertIn("invalid JSON", body["error"])
        finally:
            stop_server(process)

    def test_timeout_replaces_the_helper(self) -> None:
        reader = self.fake_reader(
            "#!/usr/bin/env python3\nimport sys, time\ntime.sleep(30)\n"
        )
        pool = BridgePool(reader, self.records, timeout=0.2, size=1)
        started = time.monotonic()
        reply = pool.query({"op": "describe"})
        elapsed = time.monotonic() - started
        pool.close()
        self.assertFalse(reply["ok"])
        self.assertTrue(reply.get("transport_error"))
        self.assertTrue(reply["request_id"])
        self.assertLess(elapsed, 3.0)


class LiveServerTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.base = Path(self.temp.name)
        self.records = self.base / "records"
        self.records.mkdir()
        self.data = self.base / "data"
        self.assets = self.base / "assets"
        self.assets.mkdir()
        (self.assets / "index.html").write_text("ok", encoding="utf-8")
        self.runtime = runtime_run(self.records, "run_live")
        self.process, self.url = start_server(
            READER, self.records, self.data, self.assets
        )
        self.http = opener()
        call(self.http, "GET", self.url)
        status, catalog = call(self.http, "GET", f"{self.url}api/runs")
        self.run_id = next(
            run["run_id"] for run in catalog["runs"] if run["name"] == "run_live"
        )

    def tearDown(self) -> None:
        stop_server(self.process)
        self.temp.cleanup()

    def send(self, kind: str, transport_seq: int, payload: dict) -> None:
        envelope = {
            "version": 1,
            "emitter_id": "e" * 32,
            "run_path": str(self.runtime),
            "source": "runtime",
            "transport_seq": str(transport_seq),
            "kind": kind,
            "payload": payload,
        }
        client = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            client.sendto(
                json.dumps(envelope).encode("utf-8"), str(self.data / "live.sock")
            )
        finally:
            client.close()

    def sample(self, stamp: int, seq: int, q0: float) -> dict:
        return {
            "kind": "sample",
            "stamp_us": str(stamp),
            "state_seq": str(seq),
            "command_present": True,
            "feedback_valid": True,
            "joint_count": 2,
            "q": [q0, 0.0],
            "joint_valid": [True, True],
        }

    def test_snapshot_range_events_and_revision(self) -> None:
        self.send("hello", 1, {})
        self.send("sample", 2, self.sample(1000, 1, 0.25))
        self.send("sample", 3, self.sample(3000, 3, 0.75))
        time.sleep(0.1)
        status, snapshot = call(
            self.http,
            "GET",
            f"{self.url}api/live/snapshot?run_id={self.run_id}"
            "&signal_ids=runtime%2Fleft_hip%2Fq&begin_us=0&end_us=5000",
        )
        self.assertEqual(status, 200)
        self.assertTrue(snapshot["ok"])
        self.assertEqual(len(snapshot["series"][0]["points"]), 2)
        status, catalog = call(self.http, "GET", f"{self.url}api/runs")
        live_run = next(run for run in catalog["runs"] if run["run_id"] == self.run_id)
        self.assertEqual(status, 200)
        self.assertTrue(live_run["live"]["active"])
        self.assertGreaterEqual(live_run["live"]["age_ms"], 0)
        revision = snapshot["revision"]
        status, unchanged = call(
            self.http,
            "GET",
            f"{self.url}api/live/snapshot?run_id={self.run_id}"
            "&signal_ids=runtime%2Fleft_hip%2Fq&begin_us=0&end_us=5000"
            f"&after_revision={revision}",
        )
        self.assertEqual(status, 200)
        self.assertFalse(unchanged["changed"])

        status, live_range = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{self.run_id}/range"
            "?signal_ids=runtime%2Fleft_hip%2Fq&begin_us=0&end_us=5000"
            "&pixel_width=10",
        )
        self.assertEqual(status, 200)
        self.assertTrue(live_range["live"]["active"])
        self.assertEqual(len(live_range["series"][0]["points"]), 2)

        self.send(
            "fault",
            4,
            {
                "record_seq": "9",
                "detected_stamp_us": "1200",
                "state_seq": "10",
                "fault_id": "3",
                "joint_index": 0,
                "reason": 5,
                "condition": 8,
            },
        )
        time.sleep(0.1)
        status, events = call(
            self.http,
            "GET",
            f"{self.url}api/runs/{self.run_id}/events?begin_us=0",
        )
        self.assertEqual(status, 200)
        self.assertEqual(len(events["events"]), 1)
        self.assertEqual(events["events"][0]["record_seq"], "9")
        self.assertTrue(events["live"]["active"])

    def test_service_restart_does_not_join_old_tail(self) -> None:
        self.send("hello", 1, {})
        self.send("sample", 2, self.sample(1000, 1, 0.5))
        time.sleep(0.1)
        stop_server(self.process)
        self.process, self.url = start_server(
            READER, self.records, self.data, self.assets
        )
        self.http = opener()
        call(self.http, "GET", self.url)
        status, snapshot = call(
            self.http,
            "GET",
            f"{self.url}api/live/snapshot?run_id={self.run_id}"
            "&signal_ids=runtime%2Fleft_hip%2Fq&begin_us=0&end_us=5000",
        )
        self.assertEqual(status, 404)
        self.assertFalse(snapshot["ok"])


BENCH_URDF = """<?xml version="1.0"?>
<robot name="bench-mini">
  <link name="base_link">
    <visual>
      <geometry><mesh filename="meshes/base.stl"/></geometry>
    </visual>
  </link>
  <link name="hip_link"/>
  <link name="knee_link"/>
  <joint name="left_hip" type="revolute">
    <parent link="base_link"/>
    <child link="hip_link"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="10" velocity="1"/>
  </joint>
  <joint name="left_knee" type="continuous">
    <parent link="hip_link"/>
    <child link="knee_link"/>
    <origin xyz="0 0 -0.2" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
</robot>
"""

BENCH_STL = "solid base\nendsolid base\n"


def monotonic_us() -> int:
    return int(time.monotonic() * 1_000_000)


def host_boot_id() -> str:
    return Path("/proc/sys/kernel/random/boot_id").read_text(encoding="ascii").strip()


def bench_bundle(base: Path, urdf_text: str = BENCH_URDF) -> Path:
    bundle = base / "bench"
    (bundle / "meshes").mkdir(parents=True, exist_ok=True)
    (bundle / "meshes" / "base.stl").write_text(BENCH_STL, encoding="utf-8")
    (bundle / "secret.txt").write_text("not referenced", encoding="utf-8")
    urdf = bundle / "robot.urdf"
    urdf.write_text(urdf_text, encoding="utf-8")
    return urdf


def sim_preparation_bundle(
    base: Path,
    mesh: str = "../meshes/base.stl",
    urdf_dir: str = "urdf",
) -> tuple[Path, Path]:
    """A production-shaped Sim source: `urdf/robot.urdf` plus sibling meshes."""
    profile = base / "robot"
    (profile / urdf_dir).mkdir(parents=True, exist_ok=True)
    (profile / "meshes").mkdir(parents=True, exist_ok=True)
    (profile / "meshes" / "base.stl").write_text(BENCH_STL, encoding="utf-8")
    (base / "outside.stl").write_text(BENCH_STL, encoding="utf-8")
    urdf = profile / urdf_dir / "robot.urdf"
    urdf.write_text(BENCH_URDF.replace("meshes/base.stl", mesh), encoding="utf-8")
    simulation = profile / "simulation.json"
    simulation.write_text(
        json.dumps(
            {
                "schema_version": 1,
                "engine": "mujoco_warp",
                "physics_dt_us": 1000,
                "physics": {
                    "self_collision": False,
                    "joint_damping": 0,
                    "joint_frictionloss": 0,
                    "contact_friction": [1.0, 0.005, 0.0001],
                    "ground_clearance_m": 0.002,
                },
            }
        ),
        encoding="utf-8",
    )
    return urdf, simulation


def run_config(
    base: Path,
    urdf: Path | None = None,
    imu_link: str | None = None,
    urdf_path: str | None = None,
) -> Path:
    """Write run -> instance -> model, each reference relative to its file.

    The returned run file exercises every relative base: the run names the
    instance, the instance names the model, and the model names the URDF.
    """
    deployment = base / "deployment"
    model_dir = deployment / "model"
    model_dir.mkdir(parents=True, exist_ok=True)
    model = {"schema_version": 1, "model_id": "bench-test", "revision": "1"}
    if urdf is not None or urdf_path is not None:
        model["urdf_path"] = (
            urdf_path if urdf_path is not None else os.path.relpath(urdf, model_dir)
        )
    if imu_link is not None:
        model["imu_link"] = imu_link
    (model_dir / "model.json").write_text(json.dumps(model), encoding="utf-8")
    instance = {"schema_version": 1, "robot_model": "model/model.json"}
    (deployment / "instance.json").write_text(json.dumps(instance), encoding="utf-8")
    config = base / "config" / "run.json"
    config.parent.mkdir(parents=True, exist_ok=True)
    config.write_text(
        json.dumps(
            {"schema_version": 1, "robot_instance": "../deployment/instance.json"}
        ),
        encoding="utf-8",
    )
    return config


class BenchServerTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.base = Path(self.temp.name)
        self.records = self.base / "records"
        self.records.mkdir()
        self.data = self.base / "data"
        self.assets = self.base / "assets"
        self.assets.mkdir()
        (self.assets / "index.html").write_text("ok", encoding="utf-8")
        self.run = runtime_run(
            self.records,
            "run_bench",
            boot_id=Path("/proc/sys/kernel/random/boot_id")
            .read_text(encoding="ascii")
            .strip(),
            backend="real",
            joints=["left_hip", "left_knee"],
            imu_frame="base_link",
        )
        self.urdf = bench_bundle(self.base)
        self.process = None

    def tearDown(self) -> None:
        if self.process is not None:
            stop_server(self.process)
        self.temp.cleanup()

    def start(
        self,
        urdf: Path | None = None,
        imu_link: str | None = None,
        *,
        pair: bool = True,
        simulation: Path | None = None,
    ) -> None:
        self.config = run_config(
            self.base,
            (urdf or self.urdf) if pair else None,
            imu_link,
        )
        self.process, self.url = start_server(
            READER,
            self.records,
            self.data,
            self.assets,
            self.config,
            simulation,
        )
        self.http = opener()
        call(self.http, "GET", self.url)
        status, catalog = call(self.http, "GET", f"{self.url}api/runs")
        assert status == 200
        self.run_id = next(
            run["run_id"] for run in catalog["runs"] if run["name"] == "run_bench"
        )

    def send(self, kind: str, transport_seq: int, payload: dict) -> None:
        envelope = {
            "version": 1,
            "emitter_id": "e" * 32,
            "run_path": str(self.run),
            "source": "runtime",
            "transport_seq": str(transport_seq),
            "kind": kind,
            "payload": payload,
        }
        client = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            client.sendto(
                json.dumps(envelope).encode("utf-8"), str(self.data / "live.sock")
            )
        finally:
            client.close()

    def sample(self, stamp: int, seq: int, state: int, action: int) -> dict:
        return {
            "kind": "sample",
            "stamp_us": str(stamp),
            "state_seq": str(seq),
            "execution_state": state,
            "output_action": action,
            "bench_ready": state == 5,
            "bench_key": "k",
            "backend": "real",
            "measured_q": [0.25, -0.5],
            "joint_valid": [True, True],
            "imu_valid": True,
            "imu_orientation_rpy": [0.0, 0.0, 0.0],
        }

    def sim_sample(
        self,
        host_stamp_us: int,
        seq: int = 11,
        state: int = 5,
        action: int = 3,
        *,
        boot_id: str | None = None,
        include_stamp: bool = True,
        include_boot: bool = True,
        logical_stamp: int = 5000,
    ) -> dict:
        payload = self.sample(logical_stamp, seq, state, action)
        payload["backend"] = "sim"
        if include_stamp:
            payload["host_stamp_us"] = str(host_stamp_us)
        if include_boot:
            payload["host_boot_id"] = boot_id if boot_id is not None else host_boot_id()
        return payload

    def test_bench_state_is_unavailable_without_an_active_runtime(self) -> None:
        self.start()
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])

    def test_bench_state_couples_one_current_sample(self) -> None:
        self.start()
        self.send("hello", 1, {})
        stamp = monotonic_us()
        self.send("sample", 2, self.sample(stamp, 11, 1, 0))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertTrue(body["fresh"])
        self.assertEqual(body["backend"], "real")
        self.assertEqual(body["joints"], ["left_hip", "left_knee"])
        self.assertEqual(body["sample"]["stamp_us"], str(stamp))
        self.assertEqual(body["sample"]["state_seq"], "11")
        self.assertEqual(body["sample"]["execution_state"], 1)
        self.assertEqual(body["sample"]["output_action"], 0)
        self.assertEqual(body["sample"]["bench_key"], "k")
        self.assertEqual(body["sample"]["measured_q"], [0.25, -0.5])
        self.assertEqual(body["sample"]["joint_valid"], [True, True])
        self.assertTrue(body["sample"]["imu_valid"])
        self.assertGreater(body["expires_in_ms"], 0)

    def test_bench_state_expires_when_the_stream_stops(self) -> None:
        self.start()
        self.send("hello", 1, {})
        self.send("sample", 2, self.sample(monotonic_us(), 11, 5, 3))
        time.sleep(1.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertEqual(body["expires_in_ms"], 0)

    def test_metadata_and_older_samples_do_not_renew_freshness(self) -> None:
        self.start()
        self.send("hello", 1, {})
        newest = monotonic_us() + 2000
        self.send("sample", 2, self.sample(newest, 12, 5, 3))
        time.sleep(0.6)
        # A later arrival that is not a newer sample must not extend the age of
        # the selected row.
        self.send("hello", 3, {})
        self.send("sample", 4, self.sample(newest - 2000, 11, 5, 3))
        time.sleep(0.6)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertEqual(body["sample"]["state_seq"], "12")
        # An exact retransmission is not new evidence either.
        self.send("sample", 5, self.sample(newest, 12, 5, 3))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertFalse(body["fresh"])
        self.assertEqual(body["sample"]["state_seq"], "12")

    def test_foreign_boot_is_not_fresh(self) -> None:
        metadata = json.loads((self.run / "meta.json").read_text(encoding="utf-8"))
        metadata["clock"]["boot_id"] = "another-boot"
        (self.run / "meta.json").write_text(json.dumps(metadata), encoding="utf-8")
        self.start()
        self.send("hello", 1, {})
        self.send("sample", 2, self.sample(monotonic_us(), 11, 5, 3))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertIn("different boot", body["stale_reason"])

    def test_clock_future_sample_is_not_fresh(self) -> None:
        self.start()
        self.send("hello", 1, {})
        self.send(
            "sample",
            2,
            self.sample(monotonic_us() + 2_000_000, 11, 5, 3),
        )
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertIn("future", body["stale_reason"])

    def test_urdf_model_and_confined_assets(self) -> None:
        self.start()
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertEqual(body["root_link"], "base_link")
        self.assertEqual(
            [joint["name"] for joint in body["joints"]],
            ["left_hip", "left_knee"],
        )
        self.assertEqual(body["joints"][0]["axis"], [0.0, 1.0, 0.0])
        self.assertEqual(body["assets"][0]["path"], "meshes/base.stl")
        asset_url = self.url.rstrip("/") + body["assets"][0]["url"]
        status, content = call(self.http, "GET", asset_url)
        self.assertEqual(status, 200)
        self.assertEqual(content, BENCH_STL)
        with self.http.open(asset_url, timeout=10) as response:
            self.assertEqual(
                response.headers["Content-Type"], "application/octet-stream"
            )
            self.assertEqual(response.headers["X-Content-Type-Options"], "nosniff")
        status, _ = call(self.http, "GET", f"{self.url}bench-asset/secret.txt")
        self.assertEqual(status, 404)
        status, _ = call(self.http, "GET", f"{self.url}bench-asset/..%2Fsecret.txt")
        self.assertEqual(status, 400)
        status, _ = call(opener(), "GET", f"{self.url}bench-asset/meshes/base.stl")
        self.assertEqual(status, 401)

    def test_sim_preparation_original_urdf_uses_the_converter_asset_root(self) -> None:
        urdf, simulation = sim_preparation_bundle(self.base)
        self.start(urdf, simulation=simulation)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertEqual(
            [asset["path"] for asset in body["assets"]], ["meshes/base.stl"]
        )
        asset_url = self.url.rstrip("/") + body["assets"][0]["url"]
        status, content = call(self.http, "GET", asset_url)
        self.assertEqual(status, 200)
        self.assertEqual(content, BENCH_STL)

    def test_sim_preparation_non_urdf_parent_is_not_widened(self) -> None:
        urdf, simulation = sim_preparation_bundle(self.base, urdf_dir="profile")
        self.start(urdf, simulation=simulation)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])
        self.assertIn("leaves the local bundle", body["error"])

    def test_sim_preparation_asset_outside_the_converter_root_is_refused(self) -> None:
        urdf, simulation = sim_preparation_bundle(self.base, mesh="../../outside.stl")
        self.start(urdf, simulation=simulation)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])
        self.assertIn("leaves the local bundle", body["error"])

    def test_prepared_sim_keeps_the_urdf_directory_asset_root(self) -> None:
        urdf, simulation = sim_preparation_bundle(self.base)
        prepared = json.loads(simulation.read_text(encoding="utf-8"))
        prepared["model_path"] = "robot.xml"
        simulation.write_text(json.dumps(prepared), encoding="utf-8")
        self.start(urdf, simulation=simulation)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])
        self.assertIn("leaves the local bundle", body["error"])

    def test_package_mesh_resolves_against_the_package_root(self) -> None:
        package = self.base / "description"
        (package / "urdf").mkdir(parents=True)
        (package / "meshes").mkdir()
        (package / "meshes" / "base.stl").write_text(BENCH_STL, encoding="utf-8")
        urdf = package / "urdf" / "robot.urdf"
        urdf.write_text(
            BENCH_URDF.replace("meshes/base.stl", "package://irmv_v3/meshes/base.stl"),
            encoding="utf-8",
        )
        self.start(urdf)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertEqual(body["assets"][0]["path"], "meshes/base.stl")
        status, content = call(
            self.http,
            "GET",
            self.url.rstrip("/") + body["assets"][0]["url"],
        )
        self.assertEqual(status, 200)
        self.assertEqual(content, BENCH_STL)

    def test_operator_imu_link_supplies_the_unknown_frame(self) -> None:
        metadata = json.loads((self.run / "meta.json").read_text(encoding="utf-8"))
        metadata["imu"]["orientation_rpy"]["axis_frame"] = "unknown"
        (self.run / "meta.json").write_text(json.dumps(metadata), encoding="utf-8")
        self.start(imu_link="base_link")
        self.send("hello", 1, {})
        self.send("sample", 2, self.sample(monotonic_us(), 11, 5, 3))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertEqual(body["imu"]["orientation_rpy"]["axis_frame"], "base_link")
        self.assertEqual(body["imu_frame_source"], "operator")

    def test_incomplete_clock_cannot_grant_freshness(self) -> None:
        metadata = json.loads((self.run / "meta.json").read_text(encoding="utf-8"))
        metadata["clock"]["available"] = False
        (self.run / "meta.json").write_text(json.dumps(metadata), encoding="utf-8")
        self.start()
        self.send("hello", 1, {})
        self.send("sample", 2, self.sample(monotonic_us(), 11, 5, 3))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertFalse(body["fresh"])
        self.assertIn("verified same-host", body["stale_reason"])

    def test_unsupported_mesh_extension_is_refused_at_startup(self) -> None:
        broken = BENCH_URDF.replace("meshes/base.stl", "meshes/base.dae")
        (self.base / "bench" / "meshes" / "base.dae").write_text(
            "<mesh/>", encoding="utf-8"
        )
        urdf = bench_bundle(self.base, broken)
        self.start(urdf)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])
        self.assertIn("unsupported", body["error"])

    def test_asset_swap_to_symlink_is_refused_at_request_time(self) -> None:
        self.start()
        asset = self.base / "bench" / "meshes" / "base.stl"
        outside = self.base / "outside.stl"
        outside.write_text("outside", encoding="utf-8")
        asset.unlink()
        asset.symlink_to(outside)
        status, body = call(self.http, "GET", f"{self.url}bench-asset/meshes/base.stl")
        self.assertEqual(status, 404)
        self.assertNotEqual(body, "outside")
        # Replacing a parent directory with a symlink is refused too.
        asset.unlink()
        (self.base / "bench" / "meshes").rmdir()
        (self.base / "bench" / "meshes").symlink_to(self.base, target_is_directory=True)
        status, _ = call(self.http, "GET", f"{self.url}bench-asset/meshes/base.stl")
        self.assertEqual(status, 404)

    def test_fifo_asset_cannot_block_the_service(self) -> None:
        self.start()
        asset = self.base / "bench" / "meshes" / "base.stl"
        asset.unlink()
        os.mkfifo(asset)
        status, _ = call(self.http, "GET", f"{self.url}bench-asset/meshes/base.stl")
        self.assertEqual(status, 404)

    def test_missing_or_escaping_mesh_reports_an_unavailable_model(self) -> None:
        escaping = BENCH_URDF.replace("meshes/base.stl", "../outside.stl")
        (self.base / "outside.stl").write_text(BENCH_STL, encoding="utf-8")
        urdf = bench_bundle(self.base, escaping)
        self.start(urdf)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])
        self.assertIn("outside.stl", body["error"])
        stop_server(self.process)
        self.process = None
        missing = BENCH_URDF.replace("meshes/base.stl", "meshes/absent.stl")
        urdf = bench_bundle(self.base, missing)
        self.start(urdf)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])
        self.assertIn("absent.stl", body["error"])

    def launch(self, *arguments: str) -> subprocess.CompletedProcess:
        environment = dict(os.environ)
        environment["PYTHONPATH"] = str(SOURCE_ROOT)
        return subprocess.run(
            [
                sys.executable,
                "-m",
                "tools.experiment_web",
                "--records-root",
                str(self.records),
                "--data-dir",
                str(self.data),
                "--reader",
                str(READER),
                "--assets",
                str(self.assets),
                *arguments,
            ],
            cwd=str(SOURCE_ROOT),
            env=environment,
            capture_output=True,
            text=True,
            timeout=10,
        )

    def test_run_without_a_model_pair_has_no_bench_urdf(self) -> None:
        self.start(pair=False)
        status, body = call(self.http, "GET", f"{self.url}api/bench/urdf")
        self.assertEqual(status, 200)
        self.assertFalse(body["available"])
        self.assertIn("No URDF", body["error"])
        # Bench telemetry remains readable; only the pose description is absent.
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)

    def test_launcher_refuses_an_unknown_imu_link(self) -> None:
        config = run_config(self.base, self.urdf, "not_a_link")
        result = self.launch("--config", str(config))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("not in the URDF", result.stderr)

    def test_launcher_refuses_a_missing_urdf(self) -> None:
        config = run_config(self.base, urdf_path="missing.urdf")
        result = self.launch("--config", str(config))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("URDF", result.stderr)
        self.assertIn("missing.urdf", result.stderr)

    def test_launcher_names_a_missing_run_document(self) -> None:
        result = self.launch("--config", str(self.base / "absent.json"))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("cannot read", result.stderr)
        self.assertIn("absent.json", result.stderr)

    def test_launcher_refuses_the_removed_cli_pair(self) -> None:
        result = self.launch("--urdf", str(self.urdf), "--imu-link", "base_link")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("unrecognized arguments", result.stderr)


class SimBenchServerTest(unittest.TestCase):
    """Sim Bench freshness comes from each sample's host capture evidence.

    Only the harness methods are reused; the Real Bench cases above keep their
    own payload contract and must not run under Sim metadata.
    """

    start = BenchServerTest.start
    send = BenchServerTest.send
    sample = BenchServerTest.sample
    sim_sample = BenchServerTest.sim_sample
    launch = BenchServerTest.launch
    tearDown = BenchServerTest.tearDown

    def setUp(self) -> None:
        BenchServerTest.setUp(self)
        self.run = runtime_run(
            self.records,
            "run_sim",
            boot_id=host_boot_id(),
            backend="sim",
            joints=["left_hip", "left_knee"],
            imu_frame="base_link",
        )

    def test_sim_freshness_uses_the_sample_host_capture_clock(self) -> None:
        self.start()
        self.send("hello", 1, {})
        self.send("sample", 2, self.sim_sample(monotonic_us(), seq=11, state=1))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertTrue(body["fresh"])
        self.assertEqual(body["backend"], "sim")
        self.assertEqual(body["sample"]["backend"], "sim")
        self.assertGreater(body["expires_in_ms"], 0)

    def test_sim_ignores_an_unusable_run_clock_metadata(self) -> None:
        metadata = json.loads((self.run / "meta.json").read_text(encoding="utf-8"))
        metadata["clock"] = {
            "clock": "linux_clock_monotonic",
            "boot_id": "metadata-boot-not-this-host",
            "available": False,
        }
        (self.run / "meta.json").write_text(json.dumps(metadata), encoding="utf-8")
        self.start()
        self.send("hello", 1, {})
        self.send("sample", 2, self.sim_sample(monotonic_us(), seq=11, state=1))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertTrue(body["fresh"])
        self.assertIsNone(body["stale_reason"])

    def test_sim_old_host_capture_is_not_fresh(self) -> None:
        self.start()
        self.send("hello", 1, {})
        self.send(
            "sample",
            2,
            self.sim_sample(monotonic_us() - 1_600_000, seq=11, state=1),
        )
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertGreaterEqual(body["age_ms"], 1000)
        self.assertEqual(body["expires_in_ms"], 0)

    def test_sim_future_host_capture_is_not_fresh(self) -> None:
        self.start()
        self.send("hello", 1, {})
        self.send(
            "sample",
            2,
            self.sim_sample(monotonic_us() + 2_000_000, seq=11, state=1),
        )
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertIn("future", body["stale_reason"])
        self.assertIn("simulation", body["stale_reason"])

    def test_sim_foreign_boot_is_not_fresh(self) -> None:
        self.start()
        self.send("hello", 1, {})
        self.send(
            "sample",
            2,
            self.sim_sample(monotonic_us(), seq=11, boot_id="another-boot"),
        )
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertIn("different boot", body["stale_reason"])

    def test_sim_missing_host_evidence_is_not_fresh(self) -> None:
        self.start()
        self.send("hello", 1, {})
        self.send(
            "sample",
            2,
            self.sim_sample(monotonic_us(), seq=11, boot_id=""),
        )
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertIn("no host boot", body["stale_reason"])

        self.send("hello", 3, {})
        self.send(
            "sample",
            4,
            self.sim_sample(monotonic_us(), seq=12, include_stamp=False),
        )
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertIn("no host capture clock", body["stale_reason"])

    def test_sim_oversized_host_capture_is_not_fresh(self) -> None:
        self.start()
        self.send("hello", 1, {})
        payload = self.sim_sample(monotonic_us(), seq=11)
        payload["host_stamp_us"] = str(2**64)
        self.send("sample", 2, payload)
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertIn("no host capture clock", body["stale_reason"])

    def test_sim_reordered_samples_do_not_renew_freshness(self) -> None:
        self.start()
        self.send("hello", 1, {})
        newest = self.sim_sample(monotonic_us(), seq=12)
        self.send("sample", 2, newest)
        time.sleep(0.6)
        # A lower logical row arriving with a newer capture stamp must not
        # replace the selected newest row or renew its age.
        self.send("sample", 3, self.sim_sample(monotonic_us(), seq=11))
        time.sleep(0.6)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertTrue(body["available"])
        self.assertFalse(body["fresh"])
        self.assertEqual(body["sample"]["state_seq"], "12")
        # An exact retransmission of the newest row is not new evidence.
        self.send("sample", 4, newest)
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertFalse(body["fresh"])
        self.assertEqual(body["sample"]["state_seq"], "12")

    def test_sim_imu_frame_comes_from_the_declared_model_link(self) -> None:
        metadata = json.loads((self.run / "meta.json").read_text(encoding="utf-8"))
        metadata["imu"]["orientation_rpy"]["axis_frame"] = "unknown"
        (self.run / "meta.json").write_text(json.dumps(metadata), encoding="utf-8")
        self.start(imu_link="base_link")
        self.send("hello", 1, {})
        self.send("sample", 2, self.sim_sample(monotonic_us(), seq=11))
        time.sleep(0.1)
        status, body = call(self.http, "GET", f"{self.url}api/bench/state")
        self.assertEqual(status, 200)
        self.assertEqual(body["imu"]["orientation_rpy"]["axis_frame"], "base_link")
        self.assertEqual(body["imu_frame_source"], "operator")


def main() -> int:
    global READER
    parser = argparse.ArgumentParser()
    parser.add_argument("--reader", required=True)
    args, remaining = parser.parse_known_args()
    READER = Path(args.reader).resolve()
    unittest.main(argv=[sys.argv[0], *remaining], verbosity=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
