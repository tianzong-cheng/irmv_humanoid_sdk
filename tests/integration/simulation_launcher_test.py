"""Launcher preparation contracts; no optional simulator imports or DDS peers."""

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))


class LauncherTest(unittest.TestCase):
    def test_launcher_available(self):
        self.assertTrue(
            (ROOT / "tools/sim_launch.py").is_file(),
            "Task 9 independent launcher is missing",
        )

    def test_exclusive_run_directory(self):
        from sim_launch import reserve_directory

        with tempfile.TemporaryDirectory(
            prefix="launcher paths with spaces "
        ) as parent:
            path = Path(parent) / "private run"
            reserve_directory(path)
            self.assertEqual(path.stat().st_mode & 0o777, 0o700)
            sentinel = path / "bootstrap.json"
            sentinel.write_text("owned by previous run")
            with self.assertRaises(FileExistsError):
                reserve_directory(path)
            self.assertEqual(sentinel.read_text(), "owned by previous run")

    def test_fresh_independent_ids(self):
        from sim_launch import identities

        a, b = identities(), identities()
        self.assertNotEqual(a, b)
        for pair in (a, b):
            self.assertNotEqual(pair["run_id"], pair["runtime_id"])
            self.assertTrue(
                all(
                    len(bytes.fromhex(value)) == 16 and int(value, 16)
                    for value in pair.values()
                )
            )

    def test_bench_key_is_advertised_for_sim_and_remaps(self):
        import json

        from sdk_launch import configured_backend, render_key_legend
        from sim_launch import key_legend, viewer_key_allowlist

        self.assertIn("b=Bench (restart to regain control)", key_legend({}))
        self.assertIn("g=External", key_legend({}))
        self.assertIn("b", viewer_key_allowlist({}))
        self.assertIn("g", viewer_key_allowlist({}))
        self.assertIn("v", viewer_key_allowlist({"start_external": "v"}))
        self.assertNotIn("g", viewer_key_allowlist({"start_external": "v"}))
        remapped = viewer_key_allowlist({"bench": "k", "initialize": "i"})
        self.assertIn("k", remapped)
        self.assertNotIn("b", remapped)
        self.assertIn("k=Bench (restart to regain control)", key_legend({"bench": "k"}))
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "run.json").write_text(
                json.dumps(
                    {
                        "robot_instance": "instance.json",
                        "input": {"bindings": {}},
                    }
                )
            )
            instance = root / "instance.json"
            for backend, shown in (("sim", True), ("fake", False)):
                instance.write_text(json.dumps({"backend": backend}))
                self.assertEqual(configured_backend(str(root / "run.json")), backend)
                lines = render_key_legend(str(root / "run.json"))
                self.assertEqual(
                    any("b=Bench" in line for line in lines), shown, (backend, lines)
                )
            (root / "run.json").write_text(
                json.dumps(
                    {
                        "robot_instance": "instance.json",
                        "input": {"bindings": {"bench": "k"}},
                    }
                )
            )
            instance.write_text(json.dumps({"backend": "sim"}))
            text = "\n".join(render_key_legend(str(root / "run.json")))
            self.assertIn("k=Bench", text)
            self.assertNotIn("b=Bench", text)

    def test_cli_rejects_removed_external_locomotion_source(self):
        import subprocess

        result = subprocess.run(
            [
                sys.executable,
                str(ROOT / "tools/sim_launch.py"),
                "--config",
                "unused",
                "--runtime",
                "unused",
                "--application",
                "unused",
                "--python",
                "unused",
                "--locomotion-source",
                "external",
            ],
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(result.returncode, 2)
        self.assertIn("invalid choice: 'external'", result.stderr)


class ModelLaunchTest(unittest.TestCase):
    """A model-declared URDF becomes a private snapshot; legacy stays legacy."""

    def fixture(self, directory):
        import json

        p = Path(directory) / "provisioned"
        p.mkdir(parents=True)
        (p / "robot.urdf").write_text("<robot name='fixture'/>")
        (p / "policy.onnx").write_bytes(b"policy")
        model = dict(
            schema_version=1,
            model_id="fixture",
            revision="1",
            units=dict(position="rad", velocity="rad_s", torque="Nm"),
            joints=[
                dict(
                    name="joint",
                    position_min=-1,
                    position_max=1,
                    velocity_limit=10,
                    torque_limit=10,
                )
            ],
            urdf_path="robot.urdf",
            imu_link="torso",
        )
        simulation = dict(
            schema_version=1,
            engine="mujoco_warp",
            physics_dt_us=1000,
            host_startup_timeout_us=90000000,
            physics=dict(
                self_collision=False,
                foot_armature=0.01,
                leg_armature=0.01,
                joint_damping=0,
                joint_frictionloss=0,
                contact_friction=[1, 0.005, 0.0001],
                ground_clearance_m=0.002,
            ),
        )
        run = dict(
            schema_version=1,
            robot_instance="instance.json",
            application=dict(policy=dict(model_path="policy.onnx")),
            dds=dict(domain=7),
            telemetry=dict(
                directory="logs",
                recorder=dict(enabled=True, directory="records/run"),
            ),
            input=dict(bindings=dict(initialize="i")),
        )
        instance = dict(
            schema_version=1,
            robot_model="model.json",
            backend="sim",
            simulation="simulation.json",
        )
        config = p / "run.json"
        for name, document in (
            ("model.json", model),
            ("simulation.json", simulation),
            ("instance.json", instance),
        ):
            (p / name).write_text(json.dumps(document, indent=2))
        # An exact token that rounding through a Python float would change. It
        # must survive the private snapshot for the C++ loader's identity.
        (p / "run.json").write_text(
            json.dumps(run, indent=2).replace(
                '"schema_version": 1',
                '"schema_version": 1,\n  "runtime": {"intent_timeout_us": '
                "0.1000000000000000055511151231257827}",
            )
        )
        return config, p, model

    def converter(self, seen):
        import json

        def convert(
            urdf,
            output,
            simulation,
            reference_model,
            *,
            imu_link=None,
        ):
            seen.update(
                urdf=Path(urdf),
                reference_model=Path(reference_model),
                imu_link=imu_link,
            )
            output.mkdir(parents=True)
            (output / "robot.xml").write_text("<mujoco/>")
            (output / "robot.manifest.json").write_text("{}")
            source = json.loads(Path(simulation).read_text())
            return dict(
                source=source,
                engine_sha256="e" * 64,
                asset_sha256="a" * 64,
                base_body="pelvis",
                imu_site="imu",
                imu_body=imu_link,
                weld_name="support",
                initial_base_position=[0, 0, 1.25],
                initial_base_quaternion=[1, 0, 0, 0],
                initial_joint_position={"joint": 0},
                joint_mapping={"joint": dict(joint="joint", actuator="joint")},
            )

        return convert

    def test_model_pair_writes_private_snapshot_without_reprovisioning(self):
        import json

        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as d:
            config, provisioned, model = self.fixture(d)
            (provisioned / "instance.json").write_text(
                json.dumps(
                    dict(
                        robot_model="model.json",
                        imu=False,
                        buses=None,
                        actuators="invalid",
                    )
                )
            )
            originals = {
                name: (provisioned / name).read_bytes()
                for name in (
                    "run.json",
                    "instance.json",
                    "model.json",
                    "simulation.json",
                )
            }
            seen = {}
            # A relative policy path resolves against the run document, not the
            # process working directory.
            snapshot = prepare_snapshot(
                config,
                converter=self.converter(seen),
                simulation_path=provisioned / "simulation.json",
            )
            self.assertIsNotNone(snapshot)
            for name, data in originals.items():
                self.assertEqual((provisioned / name).read_bytes(), data)
            self.assertNotEqual(snapshot.directory, provisioned)
            self.assertEqual(
                seen,
                dict(
                    urdf=(provisioned / "robot.urdf").resolve(),
                    reference_model=(provisioned / "model.json").resolve(),
                    imu_link="torso",
                ),
            )
            private_run = json.loads(snapshot.config.read_text())
            self.assertEqual(private_run["robot_instance"], "instance.json")
            self.assertEqual(private_run["dds"]["domain"], 7)
            self.assertEqual(
                private_run["telemetry"],
                dict(
                    directory="logs",
                    recorder=dict(enabled=True, directory="records/run"),
                ),
            )
            self.assertEqual(
                private_run["application"]["policy"]["model_path"],
                str((provisioned / "policy.onnx").resolve()),
            )
            self.assertIn(
                "0.1000000000000000055511151231257827",
                snapshot.config.read_text(),
            )
            private_model = json.loads((snapshot.directory / "model.json").read_text())
            self.assertEqual(
                private_model["urdf_path"], str((provisioned / "robot.urdf").resolve())
            )
            self.assertEqual(private_model["joints"], model["joints"])
            self.assertEqual(private_model["imu_link"], "torso")
            private_instance = json.loads(
                (snapshot.directory / "instance.json").read_text()
            )
            self.assertEqual(private_instance["robot_model"], "model.json")
            self.assertEqual(
                private_instance, dict(schema_version=1, robot_model="model.json")
            )
            private_simulation = json.loads(
                (snapshot.directory / "simulation.json").read_text()
            )
            self.assertEqual(private_simulation["model_path"], "asset/robot.xml")
            self.assertEqual(
                private_simulation["socket_directory"],
                str(snapshot.directory / "run"),
            )
            self.assertEqual(private_simulation["base_body"], "pelvis")
            self.assertEqual(private_simulation["asset_sha256"], "a" * 64)
            self.assertEqual(private_simulation["physics_dt_us"], 1000)
            self.assertEqual(private_simulation["host_startup_timeout_us"], 90000000)
            self.assertEqual(
                private_simulation["physics"],
                dict(
                    self_collision=False,
                    foot_armature=0.01,
                    leg_armature=0.01,
                    joint_damping=0,
                    joint_frictionloss=0,
                    contact_friction=[1, 0.005, 0.0001],
                    ground_clearance_m=0.002,
                ),
            )

    def test_snapshot_reuses_prepared_asset_without_installed_onnx(self):
        import json
        import shutil

        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as d:
            config, provisioned, _ = self.fixture(d)
            (provisioned / "policy.onnx").unlink()
            model = provisioned / "prepared.xml"
            model.write_text("<mujoco/>")
            sim = provisioned / "simulation.json"
            declaration = json.loads(sim.read_text())
            declaration["model_path"] = model.name
            sim.write_text(json.dumps(declaration))

            snapshot = prepare_snapshot(config)
            self.addCleanup(shutil.rmtree, snapshot.directory)
            staged = json.loads((snapshot.directory / "simulation.json").read_text())
            self.assertEqual(staged["model_path"], str(model))
            self.assertEqual(Path(staged["model_path"]).read_text(), "<mujoco/>")
            declaration["initial_pose"] = {"joint": 0.1}
            sim.write_text(json.dumps(declaration))
            with self.assertRaisesRegex(ValueError, "preparation profile input"):
                prepare_snapshot(config)

    def test_legacy_prepared_simulation_is_untouched(self):
        import json

        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as d:
            config, provisioned, model = self.fixture(d)
            model.pop("urdf_path")
            model.pop("imu_link")
            (provisioned / "model.json").write_text(json.dumps(model))
            before = (provisioned / "model.json").read_bytes()

            def convert(*args, **kwargs):
                raise AssertionError("legacy config must not be converted")

            self.assertIsNone(prepare_snapshot(config, converter=convert))
            self.assertEqual((provisioned / "model.json").read_bytes(), before)

    def test_incomplete_or_ambiguous_description_is_refused(self):
        import json

        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as d:
            config, provisioned, model = self.fixture(d)
            cases = [
                (lambda m: m.pop("imu_link"), "imu_link"),
                (lambda m: m.update(urdf_path="missing.urdf"), "does not exist"),
            ]
            for change, message in cases:
                with self.subTest(message=message):
                    document = json.loads(json.dumps(model))
                    change(document)
                    (provisioned / "model.json").write_text(json.dumps(document))
                    with self.assertRaisesRegex(ValueError, message):
                        prepare_snapshot(
                            config,
                            converter=self.converter({}),
                        )
            (provisioned / "model.json").write_text(json.dumps(model))
            instance = json.loads((provisioned / "instance.json").read_text())
            instance["backend"] = "fake"
            (provisioned / "instance.json").write_text(json.dumps(instance))
            with self.assertRaisesRegex(ValueError, "Sim backend"):
                prepare_snapshot(
                    config,
                    converter=self.converter({}),
                )

    def test_preflight_normalizes_snapshot_and_injects_imu_body(self):
        import json
        from types import SimpleNamespace
        from unittest.mock import patch

        from sim_launch import Experiment

        with tempfile.TemporaryDirectory() as d:
            config = Path(d) / "provisioned.json"
            config.write_text("{}")
            snapshot = SimpleNamespace(
                config=Path(d) / "private" / "run.json",
                directory=Path(d) / "private",
                imu_link="torso",
                asset=dict(imu_body="torso"),
            )
            normalized = dict(
                socket_directory=str(Path(d) / "private/run"),
                asset_digest="b" * 64,
                policy_path="unused",
                engine_config=dict(q=[0, 0]),
            )
            owner = Experiment(
                config,
                Path(d) / "runtime",
                Path(d) / "app",
                binding=lambda value: {"asset": dict(imu_body="torso")},
            )
            with (
                patch("sim_launch.prepare_snapshot", return_value=snapshot),
                patch("sim_launch.validate_preparation"),
                patch(
                    "sim_launch.subprocess.check_output",
                    return_value=json.dumps(normalized),
                ) as normalize,
            ):
                result = owner.preflight()
                snapshot.imu_link = "pelvis"
                with self.assertRaisesRegex(ValueError, "IMU link.*torso"):
                    owner.preflight()
            self.assertEqual(owner.active_config, snapshot.config)
            self.assertEqual(normalize.call_args.args[0][1], str(snapshot.config))
            self.assertEqual(result["engine_config"]["imu_body"], "torso")
            self.assertEqual(owner.evidence["asset"]["imu_body"], "torso")


class NativeRunnerTest(unittest.TestCase):
    def test_closing_without_final_cannot_claim_success(self):
        import socket
        import threading

        from simulation.native_runner import NativeRunner

        runner = NativeRunner("cpu", "b", "s", threading.Event(), final_timeout=0.01)
        channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with channel, peer:
            channel.settimeout(0.02)
            peer.send(b'{"kind":"closing"}')
            with self.assertRaisesRegex(TimeoutError, "final status deadline"):
                runner._receive(channel)
            self.assertFalse(runner.coordinator.stop_proven)

    def test_status_channel_and_lost_proof(self):
        import threading

        from simulation.native_runner import NativeRunner

        class Viewer:
            def publish(self, *args):
                self.pose = args

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            binary = root / "simulation_cpu"
            binary.write_text(
                """#!/usr/bin/env python3
import json, socket, sys
fd = int(sys.argv[sys.argv.index("--status-fd") + 1])
with socket.socket(fileno=fd) as channel:
    channel.settimeout(3)
    def send(kind, **fields):
        channel.send(json.dumps(dict(kind=kind, **fields)).encode())
    send("ready")
    if "--viewer" in sys.argv:
        send("pose", qpos=[1.0], physics_step=6, released=True, completed_host_us=42)
    send("runtime_only")
    if channel.recv(32) == b"shutdown":
        send("final", state="Closed", step=3, stop_proven=True,
             release_state="Released", release_events=[{"detail": "x" * 70000}],
             release_event_drops=0, runtime_only=True, failure="", physics_in_flight=False)
"""
            )
            binary.chmod(0o700)
            for orderly in (True, False):
                ready = threading.Event()
                runner = NativeRunner(binary, root / "b", root / "s", ready)
                if orderly:
                    runner.viewer = Viewer()
                results = []
                thread = threading.Thread(target=lambda: results.append(runner.run()))
                thread.start()
                self.assertTrue(ready.wait(3))
                if orderly:
                    runner.request_shutdown()
                else:
                    runner.request_stop()
                thread.join(5)
                self.assertFalse(thread.is_alive())
                self.assertEqual(results, [0 if orderly else 1])
                c = runner.coordinator
                self.assertTrue(c.runtime_only)
                self.assertEqual(c.stop_proven, orderly)
                if orderly:
                    self.assertEqual(runner.viewer.pose, ([1.0], 6, True, 42))
                    self.assertEqual(c.step, 3)
                    self.assertEqual(c.release_events, [{"detail": "x" * 70000}])
                else:
                    self.assertEqual(c.state, "Failed")
                    self.assertIn("final", c.failure)


class OwnershipTest(unittest.TestCase):
    def fixture(self, directory, engine_factory=None, domain=None):
        import json
        from unittest.mock import patch

        from sim_launch import Experiment

        sys.path.insert(0, str(ROOT / "tests/support/simulation"))
        from fake_engine import FakeEngine

        d = Path(directory)
        normalized = dict(
            socket_directory=str(d / "run"),
            asset_digest="b" * 64,
            policy_path="unused",
            config_digest="a" * 64,
            application_digest="c" * 64,
            engine_digest="d" * 64,
            physics_dt_us=1000,
            control_dt_us=2000,
            startup_timeout_us=2000000,
            phase_timeout_us=1000000,
            engine_config=dict(q=[0, 0]),
        )
        owner = Experiment(
            d / "config with spaces.json",
            d / "runtime with spaces",
            d / "app with spaces",
            domain=domain,
            engine_factory=engine_factory or FakeEngine,
            binding=lambda n: {},
        )
        return owner, patch(
            "sim_launch.subprocess.check_output", return_value=json.dumps(normalized)
        )

    def test_cancel_before_readiness_starts_no_children(self):
        import threading
        from unittest.mock import patch

        entered = threading.Event()
        release = threading.Event()

        class WaitingEngine:
            def initialize(self, c):
                entered.set()
                release.wait(3)
                raise ValueError("cancelled initialization")

            def close(self):
                pass

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d, WaitingEngine)

            def cancel():
                self.assertTrue(entered.wait(2))
                owner.notify_shutdown()

            notifier = threading.Thread(target=cancel)
            with normalize, patch("sim_launch.subprocess.Popen") as spawn:
                notifier.start()
                try:
                    self.assertIs(owner.start(), owner)
                    self.assertTrue(owner.evidence["startup_cancelled"])
                    self.assertFalse(owner.runner.coordinator.stop_proven)
                    self.assertFalse(owner.evidence["runtime_spawned"])
                    self.assertFalse(owner.thread.is_alive())
                    spawn.assert_not_called()
                finally:
                    release.set()
                    notifier.join(2)
                    owner.close()
                    if owner.runner.worker:
                        owner.runner.worker.join(2)

    def test_cancel_between_spawns_never_starts_application(self):
        from unittest.mock import Mock, patch

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d)
            child = Mock()
            child.poll.return_value = 0
            child.returncode = 0

            def spawn(*a, **kw):
                owner.notify_shutdown()
                return child

            with (
                normalize,
                patch("sim_launch.subprocess.Popen", side_effect=spawn) as launch,
            ):
                try:
                    owner.start()
                    self.assertEqual(launch.call_count, 1)
                    self.assertEqual(len(owner.children), 1)
                    self.assertTrue(owner.evidence["runtime_spawned"])
                    self.assertTrue(owner.evidence["startup_cancelled"])
                    self.assertFalse(owner.thread.is_alive())
                    self.assertFalse(owner.runner.coordinator.stop_proven)
                finally:
                    owner.close()

    def test_cancel_during_log_open_is_checked_at_spawn(self):
        import builtins
        from unittest.mock import patch

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d)

            def opened(path, *args, **kwargs):
                value = builtins.open(path, *args, **kwargs)
                if str(path).endswith("runtime.log"):
                    owner.notify_shutdown()
                return value

            with (
                normalize,
                patch("sim_launch.open", side_effect=opened),
                patch("sim_launch.subprocess.Popen") as spawn,
            ):
                try:
                    owner.start()
                    spawn.assert_not_called()
                    self.assertTrue(owner.evidence["startup_cancelled"])
                finally:
                    owner.close()

    def test_engine_failure_starts_no_children(self):
        from unittest.mock import patch

        class BadEngine:
            def initialize(self, c):
                raise ValueError("startup sentinel")

            def close(self):
                pass

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d, BadEngine)
            with normalize, patch("sim_launch.subprocess.Popen") as spawn:
                try:
                    with self.assertRaisesRegex(RuntimeError, "startup sentinel"):
                        owner.start()
                    spawn.assert_not_called()
                finally:
                    owner.close()
            import json

            evidence = json.loads((Path(d) / "run/evidence.json").read_text())
            self.assertEqual(evidence["state"], "Failed")
            self.assertIn("startup sentinel", evidence["failure"])
            self.assertFalse(evidence["stop_proven"])

    def test_engine_ready_precedes_children_and_socket_collision(self):
        import socket
        from unittest.mock import Mock, patch

        with tempfile.TemporaryDirectory(prefix="launcher paths with spaces ") as d:
            owner, normalize = self.fixture(d)

            def spawn(argv, **kwargs):
                self.assertTrue(
                    kwargs.get("start_new_session"),
                    "terminal signals must not hit SDK children",
                )
                self.assertIsNotNone(owner.runner.coordinator.feedback)
                self.assertTrue((Path(d) / "run/bridge.sock").exists())
                self.assertEqual(
                    argv[1:], ["--config", str(Path(d) / "config with spaces.json")]
                )
                p = Mock()
                p.poll.return_value = 0
                p.returncode = 0
                return p

            with normalize, patch("sim_launch.subprocess.Popen", side_effect=spawn):
                try:
                    owner.start()
                    self.assertEqual(len(owner.children), 2)
                    other, _ = self.fixture(d)
                    sentinel = Path(d) / "run/evidence.json"
                    sentinel.write_text("previous evidence")
                    with self.assertRaises(FileExistsError):
                        other.start()
                    other.close()
                    self.assertEqual(sentinel.read_text(), "previous evidence")
                finally:
                    owner.close()
            # Runner bind collision never deletes the existing socket.
            from simulation.main import Runner

            sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            sock.bind(str(Path(d) / "run/bridge.sock"))
            inode = (Path(d) / "run/bridge.sock").stat().st_ino
            collision = Runner(owner.runner.coordinator.b, Path(d) / "run/bridge.sock")
            self.assertEqual(collision.run(), 1)
            self.assertEqual((Path(d) / "run/bridge.sock").stat().st_ino, inode)
            sock.close()

    def test_domain_override_reaches_normalizer_and_both_peers(self):
        from unittest.mock import Mock, patch

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d, domain=17)
            spawns = []
            child = Mock()
            child.poll.return_value = 0
            child.returncode = 0

            def spawn(argv, **kwargs):
                spawns.append(list(argv))
                return child

            with (
                normalize as check_output,
                patch("sim_launch.subprocess.Popen", side_effect=spawn),
            ):
                try:
                    owner.start()
                finally:
                    owner.close()
            normalized = check_output.call_args.args[0]
            self.assertEqual(normalized[1], str(Path(d) / "config with spaces.json"))
            self.assertEqual(normalized[2:], ["--domain", "17"])
            expected = [
                "--config",
                str(Path(d) / "config with spaces.json"),
                "--domain",
                "17",
            ]
            self.assertEqual([argv[1:] for argv in spawns], [expected, expected])

    def test_partial_spawn_cleanup_only_owned_children(self):
        from unittest.mock import Mock, patch

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d)
            child = Mock()
            child.poll.return_value = None
            with (
                normalize,
                patch(
                    "sim_launch.subprocess.Popen",
                    side_effect=[child, OSError("app spawn")],
                ),
            ):
                try:
                    with self.assertRaisesRegex(OSError, "app spawn"):
                        owner.start()
                finally:
                    owner.close()
            child.terminate.assert_called_once()
            child.wait.assert_called_once()
            self.assertEqual(len(owner.children), 1)

    def test_runner_and_both_child_codes_are_required(self):
        from unittest.mock import Mock

        from sim_launch import Experiment

        for runner_code, codes, proven in [
            (1, [0, 0], True),
            (0, [0, 3], True),
            (0, [1, 0], True),
            (0, [0, 0], False),
            (0, [0, 0], True),
        ]:
            owner = Experiment("config", "runtime", "app")
            owner.thread = Mock()
            owner.thread.is_alive.return_value = False
            owner.result = runner_code
            owner.runner = Mock()
            c = owner.runner.coordinator
            c.state = "Closed"
            c.failure = ""
            c.stop_proven = proven
            c.runtime_only = True
            c.release_state = "Released"
            c.release_event_drops = 0
            c.release_events = []
            c.step = 10
            owner.children = [Mock(), Mock()]
            for child, code in zip(owner.children, codes):
                child.wait.return_value = code
            self.assertEqual(
                owner.wait(),
                0 if runner_code == 0 and codes == [0, 0] and proven else 1,
            )

    def test_none_preflight_validates_prepared_asset_not_disabled_local_policy(self):
        import json
        from unittest.mock import patch

        from sim_launch import Experiment
        from simulation.assets import closure

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            model = root / "robot.xml"
            model.write_text("<mujoco/>")
            asset = closure(model)
            model.with_suffix(".manifest.json").write_text(
                json.dumps(dict(prepared_closure=asset, policy_sha256="a" * 64))
            )
            normalized = dict(
                socket_directory=str(root / "run"),
                engine="mujoco_warp",
                engine_digest="c" * 64,
                engine_config=dict(model_path=str(model)),
                asset_digest=asset["digest"],
                policy_path=str(root / "not-installed.onnx"),
            )
            owner = Experiment(
                root / "config",
                root / "runtime",
                root / "application",
                locomotion_source="none",
            )
            with (
                patch("simulation.assets.engine_identity", return_value=("c" * 64, {})),
                patch(
                    "sim_launch.subprocess.check_output",
                    return_value=json.dumps(normalized),
                ),
            ):
                owner.preflight()
                self.assertIsNone(owner.evidence["policy_sha256"])
                owner.locomotion_source = "local"
                with self.assertRaises(FileNotFoundError):
                    owner.preflight()
                owner.locomotion_source = "none"
                model.write_text('<mujoco model="changed"/>')
                with self.assertRaisesRegex(ValueError, "asset closure"):
                    owner.preflight()

    def test_clean_exit_preserves_runtime_unless_stop_all(self):
        from unittest.mock import Mock

        from sim_launch import Experiment

        def settle(stop_all):
            owner = Experiment("config", "runtime", "app", stop_all=stop_all)
            owner.thread = Mock()
            owner.thread.is_alive.side_effect = [True, False]
            owner.result = 0
            owner.runner = Mock()
            coordinator = owner.runner.coordinator
            coordinator.state = "ApplicationPhase"
            coordinator.failure = ""
            coordinator.stop_proven = True
            coordinator.runtime_only = True
            coordinator.release_state = "Released"
            coordinator.release_event_drops = 0
            coordinator.release_events = []
            coordinator.step = 10
            owner.children = [Mock(), Mock()]
            owner.children[0].poll.return_value = None
            owner.children[1].poll.return_value = 0
            for child in owner.children:
                child.wait.return_value = 0
            self.assertEqual(owner.wait(), 0)
            return owner

        preserved = settle(False)
        preserved.runner.request_shutdown.assert_not_called()
        preserved.runner.request_stop.assert_not_called()
        self.assertTrue(preserved.evidence["runtime_only"])

        stopped = settle(True)
        stopped.runner.request_shutdown.assert_called_once()
        stopped.runner.request_stop.assert_not_called()
        self.assertTrue(stopped.evidence["runtime_only"])

    def test_viewer_start_failure_never_spawns_sdk(self):
        from unittest.mock import patch

        class FailedViewer:
            def __init__(self, *args, **kwargs):
                self.closed = False

            def start(self, timeout):
                raise RuntimeError("native window unavailable")

            def close(self):
                self.closed = True

            def status(self):
                return dict(state="error", error="native window unavailable")

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d)
            owner.viewer_enabled = True
            owner.viewer_factory = FailedViewer
            with normalize, patch("sim_launch.subprocess.Popen") as spawn:
                try:
                    with self.assertRaisesRegex(
                        RuntimeError, "native window unavailable"
                    ):
                        owner.start()
                    spawn.assert_not_called()
                finally:
                    owner.close()
            self.assertTrue(owner.viewer.closed)
            self.assertFalse(owner.runner.coordinator.stop_proven)

    def test_closed_viewer_does_not_cancel_ready_experiment(self):
        from unittest.mock import Mock, patch

        class ClosedViewer:
            def __init__(self, *args, **kwargs):
                self.closed = False

            def start(self, timeout):
                pass

            def publish(self, *args):
                pass

            def update_application_mode(self, _mode):
                pass

            def close(self):
                self.closed = True

            def status(self):
                return dict(state="closed")

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d)
            owner.viewer_enabled = True
            owner.viewer_factory = ClosedViewer
            child = Mock()
            child.poll.return_value = 0
            child.returncode = 0
            with normalize, patch("sim_launch.subprocess.Popen", return_value=child):
                try:
                    owner.start()
                    self.assertEqual(len(owner.children), 2)
                    self.assertFalse(owner.runner.stop.is_set())
                    self.assertIsNotNone(owner.runner.coordinator.feedback)
                    self.assertEqual(owner.viewer.status()["state"], "closed")
                finally:
                    owner.close()
            self.assertTrue(owner.viewer.closed)

    def test_shadowless_flag_opens_viewer_with_the_mode_set(self):
        from unittest.mock import Mock, patch

        seen = {}

        class RecordingViewer:
            def __init__(self, *args, **kwargs):
                seen.update(kwargs)
                self.closed = False

            def start(self, timeout):
                pass

            def publish(self, *args):
                pass

            def update_application_mode(self, _mode):
                pass

            def close(self):
                self.closed = True

            def status(self):
                return dict(state="closed")

        with tempfile.TemporaryDirectory() as d:
            owner, normalize = self.fixture(d)
            # Only the shadow option is given: it must still open a viewer, and
            # it must tell the publisher to clear the shadow pass.
            owner.viewer_enabled = True
            owner.viewer_no_shadow = True
            owner.viewer_factory = RecordingViewer
            child = Mock()
            child.poll.return_value = 0
            child.returncode = 0
            with normalize, patch("sim_launch.subprocess.Popen", return_value=child):
                try:
                    owner.start()
                    self.assertIs(seen.get("no_shadow"), True)
                    self.assertIs(seen.get("follow"), False)
                finally:
                    owner.close()
            self.assertTrue(owner.viewer.closed)

    def test_owner_closes_active_application(self):
        self.active_close("healthy")

    def test_bench_latch_keeps_phases_and_stops_without_actuator_write(self):
        self.active_close("bench")

    def test_bench_application_exit_confirms_no_drive_then_owner_closes(self):
        self.active_close("bench_exit")

    def test_owner_cancels_pending_inference(self):
        self.active_close("pending")

    def test_owner_preserves_preexisting_application_fault(self):
        self.active_close("fault")

    def test_alternate_grid_production_handoff(self):
        self.active_close("alternate")

    def test_owner_missing_application_proof_fails(self):
        self.active_close("missing")

    def test_owner_wrong_application_proof_fails(self):
        self.active_close("wrong")

    def test_owner_unsolicited_application_proof_fails(self):
        self.active_close("unsolicited")

    def test_owner_wrong_run_application_proof_fails(self):
        self.active_close("wrong_run")

    def test_owner_application_disconnect_fails(self):
        self.active_close("disconnect")

    def active_close(self, mode):
        import json
        import subprocess
        import time

        from sim_launch import Experiment
        from simulation.main import Runner

        sys.path.insert(0, str(ROOT / "tests/support/simulation"))
        from fake_engine import FakeEngine
        from launch_fixture import prepare, simulation_path, update_simulation

        engines = []

        class Engine(FakeEngine):
            def initialize(self, c):
                super().initialize(dict(q=[0, 0]))
                self.closes = 0
                engines.append(self)

            def close(self):
                self.closes += 1
                super().close()

        class Keys(Runner):
            torques = []

            def _advance(self, event):
                if event.frame is not None and event.frame.kind == 3:
                    self.torques.append(event.frame.payload)
                return super()._advance(event)

            def _actions(self, actions):
                for action in actions:
                    if (
                        action.kind == "send"
                        and action.peer == 3
                        and action.frame.kind == 15
                    ):
                        if mode in ("bench", "bench_exit"):
                            if action.frame.control_step in (100, 300):
                                owner.children[1].stdin.write(b"b")
                                owner.children[1].stdin.flush()
                            continue
                        key = {60: b"d", 70: b"i", 120: b"l"}.get(
                            action.frame.control_step
                        )
                        if key and mode != "fault":
                            owner.children[1].stdin.write(key)
                            owner.children[1].stdin.flush()
                        elif mode == "fault" and action.frame.control_step in (60, 70):
                            owner.children[1].stdin.write(
                                {60: b"d", 70: b"i"}[action.frame.control_step]
                            )
                            owner.children[1].stdin.flush()
                from dataclasses import replace

                filtered = []
                for action in actions:
                    if (
                        mode == "unsolicited"
                        and action.kind == "send"
                        and action.peer == 3
                        and action.frame.kind == 17
                    ):
                        filtered.append(
                            replace(
                                action,
                                frame=replace(
                                    action.frame,
                                    kind=19,
                                    payload=dict(write_id=1, state_seq=1),
                                ),
                            )
                        )
                        continue
                    if (
                        action.kind == "send"
                        and action.peer == 3
                        and action.frame.kind == 19
                    ):
                        if mode == "missing":
                            continue
                        if mode == "wrong":
                            action = replace(
                                action, frame=replace(action.frame, phase=3)
                            )
                        if mode == "wrong_run":
                            action = replace(
                                action, frame=replace(action.frame, run_id=b"X" * 16)
                            )
                    filtered.append(action)
                return super()._actions(filtered)

        with tempfile.TemporaryDirectory(prefix="fixwave active SDK ") as directory:
            d = Path(directory)
            config = prepare(ROOT, BUILD, d)
            cfg = json.loads(config.read_text())
            update_simulation(config, host_phase_timeout_us=1000000)
            if mode == "alternate":
                cfg["runtime"]["control_hz"] = 1000
            if mode == "fault":
                cfg["application"]["initialization"]["target_position"]["test_left"] = (
                    0.04
                )
                cfg["application"]["initialization"]["trajectory"]["duration_us"] = (
                    20000
                )
                cfg["application"]["initialization"]["trajectory"]["deadline_us"] = (
                    100000
                )
            if mode == "pending":
                import importlib.util

                spec = importlib.util.spec_from_file_location(
                    "generator", ROOT / "tools/make_test_model.py"
                )
                generator = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(generator)
                fixture = json.loads((d / "deployment.json").read_text())
                generator.save(
                    d / "models",
                    "delayed.onnx",
                    generator.make_model(
                        generator.long_running_graph(
                            fixture["model"]["input"]["dimension"], 2, iterations=200000
                        ),
                        fixture,
                    ),
                )
                cfg["application"]["policy"]["model_path"] = str(
                    d / "models/delayed.onnx"
                )
            config.write_text(json.dumps(cfg))
            profile = simulation_path(config)
            instance = config.parent / cfg["robot_instance"]
            model = json.loads(instance.read_text())["robot_model"]
            instance.write_text(json.dumps(dict(robot_model=model, buses=False)))
            owner = Experiment(
                config,
                BUILD / "robot_runtime",
                BUILD / "application",
                simulation_path=profile,
                engine_factory=Engine,
                binding=lambda n: {"fixture_only": True},
                runner_type=Keys,
                application_stdin=subprocess.PIPE,
            )
            try:
                owner.start()
                end = time.monotonic() + 30
                while time.monotonic() < end:
                    output = (d / "run/application.log").read_text()
                    if mode == "pending":
                        ready = "simulation inference pending" in output
                    elif mode == "fault":
                        ready = "cause=InitializationFailed" in output
                    elif mode in ("bench", "bench_exit"):
                        ready = (
                            "behavior=Bench" in output
                            and owner.runner.coordinator.state == "RuntimeTick"
                            and sum(t["write_id"] == 0 for t in owner.runner.torques)
                            >= 2
                        )
                    else:
                        ready = owner.runner.coordinator.step >= 150
                    if ready:
                        if mode == "pending":
                            self.assertEqual(owner.runner.coordinator.step, 120)
                            self.assertEqual(
                                owner.runner.coordinator.state, "ApplicationPhase"
                            )
                        break
                    self.assertIsNone(
                        owner.result, (owner.runner.coordinator.failure, output)
                    )
                    time.sleep(0.002)
                self.assertTrue(ready, (mode, output))
                self.assertGreater(
                    owner.runner.coordinator.feedback.host_stamp_us, 0, mode
                )
                self.assertFalse(owner.runner.coordinator.runtime_only)
                self.assertIsNone(owner.children[1].poll())
                if mode == "disconnect":
                    owner.children[1].kill()
                if mode == "bench_exit":
                    owner.children[1].stdin.write(b"x")
                    owner.children[1].stdin.flush()
                    deadline = time.monotonic() + 5
                    while (
                        owner.children[1].poll() is None and time.monotonic() < deadline
                    ):
                        time.sleep(0.002)
                    self.assertEqual(owner.children[1].poll(), 0)
                    text = (d / "run/application.log").read_text()
                    self.assertIn("exit no-drive=confirmed", text)
                    self.assertTrue(owner.runner.coordinator.runtime_only)
                    self.assertFalse(owner.runner.coordinator.stop_proven)
                owner.notify_shutdown()
                outcome = owner.wait()
                print(
                    "owner-close",
                    mode,
                    "result",
                    outcome,
                    "children",
                    owner.evidence["child_codes"],
                    "state",
                    owner.runner.coordinator.state,
                    "stop_proven",
                    owner.runner.coordinator.stop_proven,
                    "engine_closes",
                    engines[0].closes,
                )
                self.assertEqual(
                    outcome,
                    1
                    if mode
                    in (
                        "fault",
                        "missing",
                        "wrong",
                        "wrong_run",
                        "unsolicited",
                        "disconnect",
                    )
                    else 0,
                    (
                        owner.runner.coordinator.failure,
                        (d / "run/application.log").read_text(),
                    ),
                )
                if mode in (
                    "missing",
                    "wrong",
                    "wrong_run",
                    "unsolicited",
                    "disconnect",
                ):
                    self.assertNotEqual(owner.evidence["child_codes"][1], 0)
                    return
                self.assertTrue(owner.runner.coordinator.stop_proven)
                self.assertEqual(
                    owner.evidence["child_codes"], [0, 3] if mode == "fault" else [0, 0]
                )
                self.assertEqual(engines[0].closes, 1)
                self.assertTrue(engines[0].closed)
                self.assertEqual(engines[0].tau, (0.0, 0.0))
                if mode in ("bench", "bench_exit"):
                    torques = owner.runner.torques
                    first = next(
                        index
                        for index, torque in enumerate(torques)
                        if not torque["accepted"]
                    )
                    self.assertEqual(torques[first]["write_id"], 0)
                    self.assertEqual(torques[first]["tau"], ())
                    self.assertTrue(
                        all(
                            not torque["accepted"]
                            and torque["write_id"] == 0
                            and not torque["tau"]
                            for torque in torques[first:]
                        )
                    )
                    c = owner.runner.coordinator
                    self.assertFalse(c.torque["accepted"])
                    self.assertEqual(c.torque["write_id"], 0)
                    self.assertEqual(c.states[-1]["execution_state"], 5)
                    self.assertEqual(c.states[-1]["output_action"], 3)
                    with (d / "run/simulation.jsonl").open() as sidecar:
                        rows = [json.loads(line) for line in sidecar]
                    self.assertTrue(
                        any(
                            row.get("kind") == "event_frame"
                            and row["frame"]["name"] == "Torque"
                            and row["frame"]["payload"]["write_id"] == 0
                            for row in rows
                        )
                    )
                    self.assertTrue(
                        all(
                            row["frame"]["payload"]["accepted"]
                            for row in rows
                            if row.get("kind") == "write_accepted"
                        )
                    )
                    from simulation.evaluate import audit_evidence

                    metrics = {}
                    with self.assertRaisesRegex(ValueError, "base never released"):
                        audit_evidence(
                            d / "run/simulation.jsonl",
                            c.b,
                            duration_us=0,
                            fall={},
                            intent=(0, 0, 0),
                            metrics=metrics,
                        )
                    intervals = [
                        row["frame"]["payload"]["write_id"]
                        for row in rows
                        if row.get("kind") == "AppliedToStep"
                    ]
                    self.assertIn(0, intervals)
                    self.assertEqual(
                        metrics["completed_applied_intervals"],
                        sum(write_id != 0 for write_id in intervals),
                    )
                else:
                    self.assertTrue(owner.runner.coordinator.torque["accepted"])
                    self.assertEqual(
                        owner.runner.coordinator.states[-1]["execution_state"], 1
                    )
            finally:
                owner.close()

    def test_application_quit_retains_runtime_then_owner_closes(self):
        import json
        import subprocess
        import time

        from sim_launch import Experiment
        from simulation.main import Runner

        sys.path.insert(0, str(ROOT / "tests/support/simulation"))
        from fake_engine import FakeEngine
        from launch_fixture import prepare

        build = BUILD
        engines = []

        class Engine(FakeEngine):
            def initialize(self, c):
                super().initialize(dict(q=[0, 0]))
                self.closes = 0
                engines.append(self)

            def close(self):
                self.closes += 1
                super().close()

        class Keys(Runner):
            def _actions(self, actions):
                for action in actions:
                    if (
                        action.kind == "send"
                        and action.peer == 3
                        and action.frame.kind == 15
                    ):
                        key = {60: b"d", 70: b"i", 120: b"l", 150: b"x"}.get(
                            action.frame.control_step
                        )
                        if key:
                            owner.children[1].stdin.write(key)
                            owner.children[1].stdin.flush()
                return super()._actions(actions)

        with tempfile.TemporaryDirectory(prefix="t9 sdk spaces ") as directory:
            d = Path(directory)
            config = prepare(ROOT, build, d)
            owner = Experiment(
                config,
                build / "robot_runtime",
                build / "application",
                engine_factory=Engine,
                binding=lambda n: {"fixture_only": True},
                runner_type=Keys,
                application_stdin=subprocess.PIPE,
            )
            try:
                owner.start()
                end = time.monotonic() + 30
                while owner.runner.coordinator.step < 450 and time.monotonic() < end:
                    self.assertIsNone(owner.result, owner.runner.coordinator.failure)
                    time.sleep(0.002)
                c = owner.runner.coordinator
                self.assertGreaterEqual(c.step, 450)
                self.assertEqual(owner.children[1].wait(timeout=3), 0)
                self.assertIsNone(owner.children[0].poll())
                self.assertTrue(c.runtime_only)
                self.assertEqual(c.states[-1]["execution_state"], 2)
                self.assertEqual(c.release_state, "Released")
                owner.notify_shutdown()
                self.assertEqual(owner.wait(), 0, c.failure)
                self.assertTrue(c.stop_proven)
                self.assertEqual(engines[0].closes, 1)
            finally:
                owner.close()
            evidence = json.loads((d / "run/evidence.json").read_text())
            self.assertEqual(evidence["child_codes"], [0, 0])
            self.assertTrue(evidence["engine_ready_before_sdk"])

    def test_stop_all_closes_clean_quit_with_ordered_shutdown(self):
        import json
        import subprocess
        import time

        from sim_launch import Experiment
        from simulation.main import Runner

        sys.path.insert(0, str(ROOT / "tests/support/simulation"))
        from fake_engine import FakeEngine
        from launch_fixture import prepare

        build = BUILD
        engines = []

        class Engine(FakeEngine):
            def initialize(self, c):
                super().initialize(dict(q=[0, 0]))
                self.closes = 0
                engines.append(self)

            def close(self):
                self.closes += 1
                super().close()

        class Keys(Runner):
            def _actions(self, actions):
                for action in actions:
                    if (
                        action.kind == "send"
                        and action.peer == 3
                        and action.frame.kind == 15
                    ):
                        key = {60: b"d", 70: b"i", 120: b"l", 150: b"x"}.get(
                            action.frame.control_step
                        )
                        if key:
                            owner.children[1].stdin.write(key)
                            owner.children[1].stdin.flush()
                return super()._actions(actions)

        with tempfile.TemporaryDirectory(prefix="p1 stop all ") as directory:
            d = Path(directory)
            config = prepare(ROOT, build, d)
            owner = Experiment(
                config,
                build / "robot_runtime",
                build / "application",
                engine_factory=Engine,
                binding=lambda n: {"fixture_only": True},
                runner_type=Keys,
                application_stdin=subprocess.PIPE,
                stop_all=True,
            )
            try:
                owner.start()
                end = time.monotonic() + 30
                while owner.runner.coordinator.step < 450 and time.monotonic() < end:
                    self.assertIsNone(owner.result, owner.runner.coordinator.failure)
                    time.sleep(0.002)
                c = owner.runner.coordinator
                self.assertGreaterEqual(c.step, 450)
                self.assertEqual(owner.children[1].wait(timeout=3), 0)
                self.assertTrue(c.runtime_only)
                # No owner signal here: --stop-all alone closes the session.
                self.assertEqual(owner.wait(), 0, c.failure)
                self.assertTrue(c.stop_proven)
                self.assertEqual(c.state, "Closed")
                self.assertEqual(engines[0].closes, 1)
            finally:
                owner.close()
            evidence = json.loads((d / "run/evidence.json").read_text())
            self.assertEqual(evidence["child_codes"], [0, 0])
            self.assertTrue(evidence["runtime_only"])
            self.assertTrue(evidence["engine_ready_before_sdk"])


if __name__ == "__main__":
    BUILD = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 else ROOT / "build"
    unittest.main()
