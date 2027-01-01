"""Validation tests use real compiled models, without stepping a CPU engine."""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))


class ValidationTest(unittest.TestCase):
    def test_adapter_exists(self):
        try:
            from tools.simulation.mujoco_warp_engine import MujocoWarpEngine
        except ImportError as error:
            self.fail(f"required engine adapter missing: {error}")
        engine = MujocoWarpEngine()
        for action in (
            engine.read_feedback,
            engine.release_base,
            lambda: engine.step(1),
            lambda: engine.apply_torque([0.0]),
        ):
            with self.assertRaises(RuntimeError):
                action()
        engine.close()
        engine.close()

    def test_real_warp_buffers_reject_overflow_and_invalid_torque(self):
        # CPU storage only: no CPU physics and no substitute GPU acceptance.
        import mujoco
        import mujoco_warp as mjw
        import warp as wp

        from tools.simulation.mujoco_warp_engine import MujocoWarpEngine

        model = mujoco.MjModel.from_xml_path(
            str(ROOT / "tests/support/simulation/free_base.xml")
        )
        engine = MujocoWarpEngine()
        with wp.ScopedDevice("cpu"):
            engine._data = mjw.make_data(model, nworld=1)
        engine._wp, engine._device = wp, wp.get_device("cpu")
        engine._layout = dict(mapping=[(7, 6, 0)])
        engine._ready = True
        try:
            engine._check_overflow()
            for field, limit in [
                ("nacon", engine._data.naconmax),
                ("nefc", engine._data.njmax),
                ("ncollision", engine._data.naconmax),
            ]:
                array = getattr(engine._data, field)
                values = array.numpy()
                original = values.copy()
                values.flat[0] = limit + 1
                array.assign(values)
                with self.assertRaises(RuntimeError):
                    engine._check_overflow()
                array.assign(original)
            for torque in ([], [float("nan")], [float("inf")], [1, 2]):
                with self.assertRaises(ValueError):
                    engine.apply_torque(torque)
            engine.apply_torque([0.01])
            self.assertFalse(engine._ctrl_host.pinned)
            self.assertAlmostEqual(
                float(engine._data.ctrl.numpy()[0, 0]), 0.01, places=8
            )
            engine.timestep_s = 0.001
            for steps in (0, -1, True, 1.5, 3600001):
                engine._physics_step = 0
                with self.assertRaises(ValueError):
                    engine.step(steps)
        finally:
            engine.close()

    def test_locomotion_rejection_fails_early_without_gpu(self):
        import runpy

        guard = runpy.run_path(
            str(ROOT / "tests/integration/simulation_mujoco_warp_test.py")
        )["check_locomotion_rejection"]
        ready = "[application] behavior=Ready runtime=Tracking reject=- stop=-"
        rejected = (
            ready
            + "\n[application] behavior=Ready runtime=Tracking reject=InvalidCommand stop=-"
        )
        timeout = (
            ready
            + "\n[application] behavior=Damping runtime=Damping reject=- stop=CommandTimeout"
        )
        guard(ready, attempted=True, released=False)
        guard(rejected, attempted=False, released=False)
        for output in (rejected, timeout):
            with self.assertRaisesRegex(AssertionError, "Locomotion protection"):
                guard(output, attempted=True, released=False)

    def test_historical_rejection_before_attempt_is_not_current_failure(self):
        import runpy

        guard = runpy.run_path(
            str(ROOT / "tests/integration/simulation_mujoco_warp_test.py")
        )["check_locomotion_rejection"]
        historical = "reject=InvalidCommand\nbehavior=Ready reject=-\n"
        guard(
            historical, attempted=True, released=False, attempt_offset=len(historical)
        )
        with self.assertRaisesRegex(AssertionError, "Locomotion protection"):
            guard(
                historical + "stop=CommandTimeout",
                attempted=True,
                released=False,
                attempt_offset=len(historical),
            )

    def test_model_contract(self):
        import mujoco

        from tools.simulation.mujoco_warp_engine import validate_model

        xml = (ROOT / "tests/support/simulation/free_base.xml").read_text()
        config = dict(
            joint_names=["joint"],
            actuator_names=["torque"],
            base_body="base",
            weld_name="support",
            imu_site="imu",
        )
        validate_model(mujoco.MjModel.from_xml_string(xml), config)
        # These defects would silently alter output-side torque or support/IMU semantics.
        for old, new in [
            ('gear="1"', 'gear="2"'),
            ('timestep="0.001"', 'timestep="0.0010005"'),
            ('timestep="0.001"', 'timestep="0.0001"'),
            ('damping="0"', 'damping="1"'),
            ('<site name="imu"/>', '<site name="imu" quat=".70710678 .70710678 0 0"/>'),
            ('ctrllimited="false"', 'ctrllimited="true" ctrlrange="-1 1"'),
            ("<motor ", "<position "),
            ('<freejoint name="root"/>', ""),
            ('body1="base"', 'body1="rotor"'),
            ('site="imu"/>\n  </sensor>', 'site="imu" cutoff="2"/>\n  </sensor>'),
        ]:
            with self.subTest(defect=new):
                with self.assertRaises(ValueError):
                    validate_model(
                        mujoco.MjModel.from_xml_string(xml.replace(old, new)), config
                    )
        for changes in [
            dict(joint_names=["missing"]),
            dict(joint_names=["joint", "joint"]),
            dict(actuator_names=[]),
            dict(imu_site="missing"),
        ]:
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    validate_model(
                        mujoco.MjModel.from_xml_string(xml), dict(config, **changes)
                    )

    def test_configured_imu_link_mounts_the_site_at_identity(self):
        import json
        import tempfile

        import mujoco
        import numpy as np

        sys.path.insert(0, str(ROOT / "tools"))
        from prepare_simulation_asset import prepare_asset

        from tools.simulation.mujoco_warp_engine import validate_model

        inertia = '<inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>'
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            urdf = p / "robot.urdf"
            urdf.write_text(f"""<robot name="imu-link-model">
              <link name="trunk">{inertia}<collision><origin xyz="0 0 -.1"/><geometry><box size=".2 .2 .1"/></geometry></collision></link>
              <link name="torso">{inertia}</link>
              <link name="leg">{inertia}</link>
              <joint name="waist" type="fixed"><parent link="trunk"/><child link="torso"/><origin xyz="0 0 .2"/></joint>
              <joint name="knee_joint" type="revolute"><parent link="torso"/><child link="leg"/><origin xyz="0 0 -.3"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="10"/></joint>
            </robot>""")
            model = p / "model.json"
            model.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        joints=[
                            dict(
                                name="knee_joint",
                                position_min=-1,
                                position_max=1,
                                velocity_limit=10,
                                torque_limit=10,
                            )
                        ],
                    )
                )
            )
            profile = p / "simulation.json"
            profile.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        engine="mujoco_warp",
                        physics_dt_us=1000,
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
                )
            )
            bundle = prepare_asset(
                urdf, p / "prepared", profile, model, imu_link="torso"
            )
            self.assertEqual(bundle["base_body"], "trunk")
            self.assertEqual(bundle["imu_body"], "torso")
            manifest = json.loads(
                bundle["path"].with_suffix(".manifest.json").read_text()
            )
            self.assertNotIn("policy_sha256", manifest)
            self.assertEqual(manifest["base_body"], "trunk")
            self.assertEqual(manifest["imu_link"], "torso")
            self.assertEqual(manifest["imu_body"], "torso")
            model = mujoco.MjModel.from_xml_path(str(bundle["path"]))
            site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "imu")
            torso = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")
            trunk = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "trunk")
            root = model.body_jntadr[trunk]
            self.assertEqual(model.site_bodyid[site], torso)
            self.assertTrue(np.array_equal(model.site_quat[site], [1, 0, 0, 0]))
            self.assertTrue(np.array_equal(model.site_pos[site], [0, 0, 0]))
            self.assertEqual(model.jnt_type[root], mujoco.mjtJoint.mjJNT_FREE)
            config = dict(
                joint_names=["knee_joint"],
                actuator_names=["knee_joint"],
                base_body="trunk",
                imu_body="torso",
                weld_name="support",
                imu_site="imu",
            )
            validate_model(model, config)
            # A legacy declaration without imu_body still means the base, so a
            # site on a child link is not silently accepted.
            with self.assertRaises(ValueError):
                validate_model(
                    model,
                    {key: value for key, value in config.items() if key != "imu_body"},
                )
            with self.assertRaises(ValueError):
                validate_model(model, dict(config, imu_body="trunk"))
            with self.assertRaises(ValueError):
                validate_model(model, dict(config, imu_body="missing"))

    def test_urdf_mujoco_extension_is_replaced_not_duplicated(self):
        """A source <mujoco> hint must not become a second root element."""
        import json
        import tempfile

        import mujoco
        from prepare_simulation_asset import prepare_asset

        inertia = '<inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>'
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            urdf = p / "robot.urdf"
            urdf.write_text(f"""<robot name="with-extension">
              <mujoco><compiler balanceinertia="true" discardvisual="true"/></mujoco>
              <link name="base">{inertia}<collision><origin xyz="0 0 -.1"/><geometry><box size=".2 .2 .1"/></geometry></collision></link>
              <link name="leg">{inertia}</link>
              <joint name="knee_joint" type="revolute"><parent link="base"/><child link="leg"/><origin xyz="0 0 -.2"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="10"/></joint>
            </robot>""")
            model = p / "model.json"
            model.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        joints=[
                            dict(
                                name="knee_joint",
                                position_min=-1,
                                position_max=1,
                                velocity_limit=10,
                                torque_limit=10,
                            )
                        ],
                    )
                )
            )
            profile = p / "simulation.json"
            profile.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        engine="mujoco_warp",
                        physics_dt_us=1000,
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
                )
            )
            bundle = prepare_asset(urdf, p / "prepared", profile, model)
            text = bundle["path"].read_text()
            self.assertEqual(text.count("<mujoco"), 1)
            self.assertIsNotNone(mujoco.MjModel.from_xml_path(str(bundle["path"])))

    def test_shared_converter_uses_model_order_for_reversed_policy(self):
        """Real CPU converter regression: reversed policy order, model stance."""
        import hashlib
        import json
        import tempfile
        from unittest.mock import patch

        import mujoco
        from prepare_simulation_asset import prepare_asset

        inertia = '<inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>'
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            urdf = p / "robot.urdf"
            urdf.write_text(f"""<robot name="reversed-model">
              <link name="base">{inertia}<collision><origin xyz="0 0 -.1"/><geometry><box size=".2 .2 .1"/></geometry></collision></link>
              <link name="link0">{inertia}</link>
              <link name="link1">{inertia}</link>
              <joint name="j0" type="revolute"><parent link="base"/><child link="link0"/><origin xyz="0 -.1 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="21" velocity="11"/></joint>
              <joint name="j1" type="revolute"><parent link="base"/><child link="link1"/><origin xyz="0 .1 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="22" velocity="12"/></joint>
            </robot>""")
            policy = p / "policy.onnx"
            policy.write_bytes(b"reversed policy")
            contract = dict(
                source=dict(
                    asset_revision=hashlib.sha256(urdf.read_bytes()).hexdigest()
                ),
                action=dict(
                    joints=["j1", "j0"],
                    default_q=[0.3, 0.1],
                    kp=[10, 10],
                    kd=[1, 1],
                ),
            )
            reference = p / "model.json"
            reference.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        joints=[
                            dict(
                                name="j0",
                                position_min=-1,
                                position_max=1,
                                velocity_limit=10,
                                torque_limit=10,
                            ),
                            dict(
                                name="j1",
                                position_min=-1,
                                position_max=1,
                                velocity_limit=10,
                                torque_limit=10,
                            ),
                        ],
                        parallel_bindings=[dict(name="ankle")],
                    )
                )
            )
            profile = p / "simulation.json"
            profile.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        engine="mujoco_warp",
                        physics_dt_us=1000,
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
                )
            )
            with (
                patch(
                    "prepare_simulation_asset.subprocess.check_output",
                    return_value=json.dumps(contract).encode(),
                ),
                patch(
                    "prepare_simulation_asset.engine_identity",
                    return_value=("e" * 64, {}),
                ),
            ):
                bundle = prepare_asset(
                    urdf,
                    p / "prepared",
                    profile,
                    reference,
                    imu_link="base",
                    policy=policy,
                    metadata_python=sys.executable,
                )
            self.assertEqual(bundle["names"], ["j0", "j1"])
            self.assertEqual(bundle["physical_limits"], [(10.0, 10.0), (10.0, 10.0)])
            self.assertEqual(bundle["initial_joint_position"], {"j0": 0.0, "j1": 0.0})
            self.assertEqual(
                bundle["joint_mapping"],
                {
                    "j0": dict(joint="j0", actuator="j0"),
                    "j1": dict(joint="j1", actuator="j1"),
                },
            )
            manifest = json.loads(
                bundle["path"].with_suffix(".manifest.json").read_text()
            )
            self.assertEqual(
                manifest["initial_geometry"]["initial_joint_position"], [0.0, 0.0]
            )
            self.assertEqual(
                manifest["engine_mapping"],
                [
                    dict(joint="j0", actuator="j0"),
                    dict(joint="j1", actuator="j1"),
                ],
            )
            model = mujoco.MjModel.from_xml_path(str(bundle["path"]))
            actuator_names = [
                mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, index)
                for index in range(model.nu)
            ]
            self.assertEqual(actuator_names, ["j0", "j1"])

    def test_launch_snapshot_binds_the_private_prepared_asset(self):
        import json
        import tempfile

        sys.path.insert(0, str(ROOT / "tools"))
        from simulation.assets import (
            engine_identity,
            verify_binding,
            verify_preparation,
        )
        from simulation.layers import resolve
        from simulation.model_launch import prepare_snapshot

        inertia = '<inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>'
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "provisioned"
            p.mkdir()
            urdf = p / "robot.urdf"
            urdf.write_text(f"""<robot name="launch-model">
              <link name="pelvis">{inertia}<collision><origin xyz="0 0 -.1"/><geometry><box size=".2 .2 .1"/></geometry></collision></link>
              <link name="torso">{inertia}</link>
              <link name="leg">{inertia}</link>
              <joint name="waist" type="fixed"><parent link="pelvis"/><child link="torso"/><origin xyz="0 0 .2"/></joint>
              <joint name="knee_joint" type="revolute"><parent link="torso"/><child link="leg"/><origin xyz="0 0 -.3"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="10"/></joint>
            </robot>""")
            policy = p / "policy.onnx"
            policy.write_bytes(b"metadata boundary fixture")
            model = dict(
                schema_version=1,
                model_id="launch-model",
                revision="1",
                units=dict(position="rad", velocity="rad_s", torque="Nm"),
                joints=[
                    dict(
                        name="knee_joint",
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
                application=dict(policy=dict(model_path=str(policy.resolve()))),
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
                ("run.json", run),
            ):
                (p / name).write_text(json.dumps(document))
            snapshot = prepare_snapshot(config)
            layers = resolve(snapshot.config, snapshot.directory / "simulation.json")
            self.assertEqual(
                layers.simulation_model_path(),
                (snapshot.directory / "asset/robot.xml").resolve(),
            )
            verify_preparation(layers.simulation, layers.simulation_path)
            asset_manifest = json.loads(
                layers.simulation_model_path().with_suffix(".manifest.json").read_text()
            )
            self.assertNotIn("policy_sha256", asset_manifest)
            self.assertEqual(
                asset_manifest["initial_geometry"]["initial_joint_position"], [0.0]
            )
            engine_digest, _ = engine_identity()
            normalized = dict(
                engine=layers.simulation["engine"],
                engine_digest=engine_digest,
                asset_digest=layers.simulation["asset_sha256"],
                policy_path="",
                engine_config=dict(
                    model_path=str(layers.simulation_model_path()),
                ),
            )
            evidence = verify_binding(normalized)
            self.assertEqual(evidence["asset"]["imu_body"], "torso")
            self.assertEqual(evidence["asset"]["base_body"], "pelvis")
            # A policy-free asset never silently admits a selected local policy.
            normalized["policy_path"] = str(policy.resolve())
            with self.assertRaisesRegex(ValueError, "records no policy"):
                verify_binding(normalized)

    def test_preparation_admits_primitive_feet_not_decoy_mesh(self):
        import itertools
        import json
        import math
        import struct
        import tempfile
        from unittest.mock import patch

        import mujoco
        import numpy as np

        sys.path.insert(0, str(ROOT / "tools"))
        from experiment_web.run_config import resolve_bench_model
        from experiment_web.urdf_model import load_urdf
        from prepare_simulation_asset import prepare
        from simulation.layers import resolve as resolve_layers
        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            # A real closed tetrahedron, deliberately far below the collision
            # foot. Visual mesh[-1] must not stand in for a primitive geom.
            vertices = [(0, 0, -5), (1, 0, -5), (0, 1, -5), (0, 0, -4)]
            faces = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
            mesh = bytes(80) + struct.pack("<I", 4)
            for face in faces:
                values = [v for i in face for v in vertices[i]]
                mesh += struct.pack("<12fH", 0, 0, 0, *values, 0)
            (p / "decoy.stl").write_bytes(mesh)
            inertia = '<inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>'
            urdf = p / "robot.urdf"
            urdf.write_text(f"""<robot name="support-regression">
              <link name="pelvis">{inertia}<visual><geometry><mesh filename="decoy.stl"/></geometry></visual></link>
              <link name="foot">{inertia}<collision><origin xyz="0 0 -.1"/><geometry><box size=".22 .08 .02"/></geometry></collision></link>
              <joint name="left_knee_joint" type="revolute"><parent link="pelvis"/><child link="foot"/><origin xyz=".1 0 -.6"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="10"/></joint>
              <link name="leg">{inertia}<collision><origin rpy=".6 0 0"/><geometry><cylinder radius=".06" length=".18"/></geometry></collision></link>
              <joint name="test_right" type="revolute"><parent link="pelvis"/><child link="leg"/><origin xyz="-.1 0 -.4"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="10"/></joint>
            </robot>""")
            model = p / "model.json"
            model.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        model_id="support-regression",
                        joints=[
                            dict(
                                name="left_knee_joint",
                                position_min=-1,
                                position_max=1,
                                velocity_limit=10,
                                torque_limit=10,
                            ),
                            dict(
                                name="test_right",
                                position_min=-1,
                                position_max=1,
                                velocity_limit=10,
                                torque_limit=10,
                            ),
                        ],
                    )
                )
            )
            profile = p / "simulation.json"
            profile.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        engine="mujoco_warp",
                        physics_dt_us=1000,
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
                )
            )
            run_template = p / "run.json"
            run_template.write_text(
                (ROOT / "config/fake/run.json")
                .read_text()
                .replace('"test_left"', '"left_knee_joint"')
            )
            # URDF import, mesh conversion, compiled kinematics and
            # preparation are real; no ONNX metadata reader participates.
            config = prepare(
                urdf,
                p / "prepared",
                run_template,
                profile,
                model,
            )
            posed = prepare(
                urdf,
                p / "posed",
                run_template,
                profile,
                model,
                dict(left_knee_joint=0.6, test_right=0.5),
            )
            profile_text = json.loads(profile.read_text())
            profile_text["initial_pose"] = dict(left_knee_joint=0.4, test_right=-0.2)
            profile.write_text(json.dumps(profile_text))
            from_profile = prepare(
                urdf,
                p / "from-profile",
                run_template,
                profile,
                model,
            )
            profile_overridden = prepare(
                urdf,
                p / "profile-overridden",
                run_template,
                profile,
                model,
                dict(left_knee_joint=0.6, test_right=0.5),
            )
            for index, case in enumerate(
                [
                    dict(left_knee_joint=True, test_right=0),
                    dict(left_knee_joint=1.5, test_right=0),
                ]
            ):
                target = p / f"rejected-{index}"
                with self.assertRaises(ValueError):
                    prepare(
                        urdf,
                        target,
                        run_template,
                        profile,
                        model,
                        case,
                    )
                self.assertFalse(target.exists())
            layers = resolve_layers(config, config.parent / "simulation.json")
            pose = resolve_bench_model(config)
            self.assertEqual(pose.imu_link, "pelvis")
            description, meshes = load_urdf(pose.urdf)
            self.assertEqual(description["root_link"], pose.imu_link)
            self.assertEqual(set(meshes), {"meshes/decoy.obj"})
            runs = [p / "first-launch", p / "second-launch"]
            for path in runs:
                path.mkdir()
            with patch("simulation.model_launch.tempfile.mkdtemp", side_effect=runs):
                snapshots = [
                    prepare_snapshot(config, simulation_path=layers.simulation_path)
                    for _ in runs
                ]
            for path, launch in zip(runs, snapshots, strict=True):
                staged = resolve_layers(launch.config, path / "simulation.json")
                self.assertEqual(
                    staged.simulation_model_path(), layers.simulation_model_path()
                )
                self.assertEqual(
                    staged.simulation["socket_directory"], str(path / "run")
                )
            simulation = layers.simulation
            self.assertEqual(
                simulation["initial_joint_position"],
                dict(left_knee_joint=0.0, test_right=0.0),
            )
            model_file = layers.simulation_model_path()
            model = mujoco.MjModel.from_xml_path(str(model_file))
            data = mujoco.MjData(model)
            for name, value in simulation["initial_joint_position"].items():
                joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
                data.qpos[model.jnt_qposadr[joint]] = value
            mujoco.mj_forward(model, data)  # Kinematics only, no CPU stepping.
            support = []
            for i in range(model.ngeom):
                if model.geom_contype[i] != 1:
                    continue
                self.assertEqual(model.geom_dataid[i], -1)
                rotation = data.geom_xmat[i].reshape(3, 3)
                position = data.geom_xpos[i]
                if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX:
                    corners = np.array(
                        list(itertools.product(*[[-s, s] for s in model.geom_size[i]]))
                    )
                    support.append(min((corners @ rotation.T + position)[:, 2]))
                else:
                    self.assertEqual(model.geom_type[i], mujoco.mjtGeom.mjGEOM_CYLINDER)
                    axis = rotation[:, 2]
                    support.append(
                        position[2]
                        - model.geom_size[i, 1] * abs(axis[2])
                        - model.geom_size[i, 0] * math.hypot(axis[0], axis[1])
                    )
            self.assertEqual(len(support), 2)
            self.assertAlmostEqual(
                simulation["initial_base_position"][2] + min(support),
                0.002,
                places=9,
            )
            manifest = json.loads(model_file.with_suffix(".manifest.json").read_text())
            self.assertEqual(manifest["collision_support_version"], 1)
            self.assertEqual(
                simulation["physics"],
                {
                    key: value
                    for key, value in manifest["physical_profile"].items()
                    if key != "physics_dt_us"
                },
            )
            self.assertEqual(
                simulation["physics_dt_us"],
                manifest["physical_profile"]["physics_dt_us"],
            )
            from sim_launch import validate_preparation
            from simulation.assets import verify_preparation

            verify_preparation(simulation, layers.simulation_path)
            validate_preparation(config, config.parent / "simulation.json")
            with self.assertRaisesRegex(ValueError, "re-prepare"):
                verify_preparation(
                    dict(
                        simulation,
                        physics=dict(simulation["physics"], leg_armature=0.02),
                    ),
                    layers.simulation_path,
                )
            # Physical model requirements come from the URDF limit, never from
            # the run's runtime safety narrowing.
            prepared_model = json.loads(layers.model_path.read_text())
            for joint in prepared_model["joints"]:
                self.assertEqual(joint["velocity_limit"], 10)
                self.assertEqual(joint["torque_limit"], 10)
            posed_cfg = json.loads(posed.read_text())
            posed_layers = resolve_layers(posed, posed.parent / "simulation.json")
            posed_simulation = posed_layers.simulation
            posed_model_file = posed_layers.simulation_model_path()
            posed_manifest = json.loads(
                posed_model_file.with_suffix(".manifest.json").read_text()
            )
            pose = dict(left_knee_joint=0.6, test_right=0.5)
            template_cfg = json.loads(run_template.read_text())
            default_cfg = json.loads(config.read_text())
            self.assertEqual(
                default_cfg["application"]["initialization"]["target_position"],
                template_cfg["application"]["initialization"]["target_position"],
            )
            self.assertEqual(
                default_cfg["application"]["initialization"]["gains"],
                template_cfg["application"]["initialization"]["gains"],
            )
            self.assertEqual(
                posed_cfg["application"]["initialization"]["target_position"],
                template_cfg["application"]["initialization"]["target_position"],
            )
            self.assertEqual(posed_simulation["initial_joint_position"], pose)
            self.assertEqual(
                posed_manifest["initial_geometry"]["initial_joint_position"], [0.6, 0.5]
            )
            for config_path, expected in (
                (from_profile, dict(left_knee_joint=0.4, test_right=-0.2)),
                (profile_overridden, pose),
            ):
                declared = resolve_layers(
                    config_path, config_path.parent / "simulation.json"
                )
                self.assertEqual(
                    declared.simulation["initial_joint_position"], expected
                )
            # A model-declared preparation profile applies initial_pose at launch.
            declared_root = p / "declared"
            declared_root.mkdir()
            declared_model = json.loads((p / "model.json").read_text())
            declared_model["urdf_path"] = "../robot.urdf"
            declared_model["imu_link"] = "pelvis"
            (declared_root / "model.json").write_text(json.dumps(declared_model))
            (declared_root / "instance.json").write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        robot_model="model.json",
                        backend="sim",
                        simulation="simulation.json",
                    )
                )
            )
            declared_run = json.loads(run_template.read_text())
            declared_run.pop("backend", None)
            (declared_root / "run.json").write_text(json.dumps(declared_run))
            (declared_root / "simulation.json").write_text(profile.read_text())
            snapshot = prepare_snapshot(declared_root / "run.json")
            import shutil

            self.addCleanup(shutil.rmtree, snapshot.directory)
            staged = json.loads((snapshot.directory / "simulation.json").read_text())
            self.assertEqual(
                staged["initial_joint_position"],
                dict(left_knee_joint=0.4, test_right=-0.2),
            )
            self.assertNotIn("initial_pose", staged)
            self.assertEqual(
                posed_manifest["initial_geometry"]["initial_base_position"],
                posed_simulation["initial_base_position"],
            )
            self.assertAlmostEqual(
                posed_manifest["initial_height_m"],
                posed_simulation["initial_base_position"][2],
                places=12,
            )
            self.assertNotAlmostEqual(
                posed_simulation["initial_base_position"][2],
                simulation["initial_base_position"][2],
                places=6,
            )


if __name__ == "__main__":
    unittest.main()
