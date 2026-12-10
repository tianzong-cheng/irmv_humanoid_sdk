"""Dependency closure is byte-attested, never inferred from the URDF alone."""

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))


class AssetTest(unittest.TestCase):
    def test_dependency_bytes_and_paths(self):
        from simulation.assets import closure

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / "model.xml").write_text('<mujoco><include file="part.xml"/></mujoco>')
            (p / "part.xml").write_text(
                '<mujoco><asset><mesh file="a.stl"/></asset></mujoco>'
            )
            (p / "a.stl").write_bytes(b"first")
            first = closure(p / "model.xml")
            self.assertEqual(len(first["files"]), 3)
            (p / "a.stl").write_bytes(b"second")
            self.assertNotEqual(first["digest"], closure(p / "model.xml")["digest"])
            (p / "part.xml").write_text(
                '<mujoco><include file="../outside.xml"/></mujoco>'
            )
            with self.assertRaises(ValueError):
                closure(p / "model.xml")

    def test_prepared_geometry_admission_refuses_manual_pose_override(self):
        from simulation.assets import admit_initial_geometry

        expected = dict(
            initial_base_position=[0, 0, 0.8],
            initial_base_quaternion=[1, 0, 0, 0],
            initial_joint_position=[-0.3, 0.6, -0.3],
        )
        manifest = dict(initial_geometry=expected)
        admit_initial_geometry(expected, manifest)
        for key in expected:
            changed = {k: list(v) for k, v in expected.items()}
            changed[key][0] += 0.1
            with self.assertRaisesRegex(ValueError, "initial geometry"):
                admit_initial_geometry(changed, manifest)
        with self.assertRaisesRegex(ValueError, "initial geometry"):
            admit_initial_geometry(expected, {})

    def test_explicit_initial_pose_contract_is_validated_and_admitted(self):
        import json
        import xml.etree.ElementTree as ET

        from prepare_simulation_asset import initial_stance, load_initial_pose
        from simulation.assets import admit_initial_geometry

        names = ["test_left", "test_right"]
        movable = {
            name: ET.fromstring(
                f'<joint name="{name}"><limit lower="-.9" upper=".9"/></joint>'
            )
            for name in names
        }
        default = [0.25, -0.3]
        self.assertEqual(initial_stance(names, movable, default, None), default)
        pose = dict(test_left=0.6, test_right=0.5)
        self.assertEqual(initial_stance(names, movable, default, pose), [0.6, 0.5])
        self.assertEqual(load_initial_pose(json.dumps(pose)), pose)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "pose.json"
            path.write_text(json.dumps(pose))
            self.assertEqual(load_initial_pose(str(path)), pose)
        for case in [
            dict(test_left=0),
            dict(test_left=0, test_right=0, other=0),
            dict(test_left=True, test_right=0),
            dict(test_left="0", test_right=0),
            dict(test_left=float("nan"), test_right=0),
            dict(test_left=float("inf"), test_right=0),
            dict(test_left=0.95, test_right=0),
        ]:
            with self.subTest(case=case):
                with self.assertRaises(ValueError):
                    initial_stance(names, movable, default, case)
        geometry = dict(
            initial_base_position=[0, 0, 0.8],
            initial_base_quaternion=[1, 0, 0, 0],
            initial_joint_position=[0.6, 0.5],
        )
        manifest = dict(initial_geometry=geometry)
        admit_initial_geometry(geometry, manifest)
        with self.assertRaisesRegex(ValueError, "initial geometry"):
            admit_initial_geometry(
                dict(geometry, initial_joint_position=default), manifest
            )

    def test_live_binding_requires_corrected_collision_support_attestation(self):
        import json
        from unittest.mock import patch

        from simulation.assets import closure, sha256, verify_binding

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            model = p / "robot.xml"
            policy = p / "policy.onnx"
            model.write_text("<mujoco/>")
            policy.write_bytes(b"policy bytes")
            geometry = dict(
                initial_base_position=[0, 0, 0.8],
                initial_base_quaternion=[1, 0, 0, 0],
                initial_joint_position=[0],
            )
            manifest = dict(
                prepared_closure=closure(model),
                policy_sha256=sha256(policy),
                initial_geometry=geometry,
            )
            path = model.with_suffix(".manifest.json")
            path.write_text(json.dumps(manifest))
            normalized = dict(
                engine_digest="e" * 64,
                asset_digest=manifest["prepared_closure"]["digest"],
                policy_path=str(policy),
                engine_config=dict(model_path=str(model), **geometry),
            )
            with patch(
                "simulation.assets.engine_identity", return_value=("e" * 64, {})
            ):
                with self.assertRaisesRegex(
                    ValueError, "collision support.*re-prepare"
                ):
                    verify_binding(normalized)
                manifest["collision_support_version"] = 1
                path.write_text(json.dumps(manifest))
                verify_binding(normalized)

    def test_preparation_physics_matches_prepared_manifest(self):
        import json

        from simulation.assets import verify_preparation

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            model = p / "robot.xml"
            model.write_text("<mujoco/>")
            profile = dict(
                physics_dt_us=1000,
                leg_armature=0.1,
                self_collision=False,
            )
            model.with_suffix(".manifest.json").write_text(
                json.dumps(dict(physical_profile=profile))
            )
            simulation = dict(
                model_path=model.name,
                physics_dt_us=1000,
                physics=dict(leg_armature=0.1, self_collision=False),
            )
            verify_preparation(simulation, p / "simulation.json")
            verify_preparation(dict(model_path=model.name), p / "simulation.json")
            target = p / "assets" / "robot.xml"
            target.parent.mkdir()
            target.write_text("<mujoco/>")
            target.with_suffix(".manifest.json").write_text(
                json.dumps(dict(physical_profile=profile))
            )
            (p / "link.xml").symlink_to(target.relative_to(p))
            # A decoy manifest beside the symlink must not stand in for the
            # resolved target's manifest.
            (p / "link.manifest.json").write_text(
                json.dumps(dict(physical_profile=dict(physics_dt_us=1)))
            )
            verify_preparation(
                dict(simulation, model_path="link.xml"), p / "simulation.json"
            )
            for changed in (
                dict(simulation, physics=dict(leg_armature=0.2, self_collision=False)),
                dict(simulation, physics_dt_us=2000),
                dict(
                    simulation,
                    physics=dict(
                        leg_armature=0.1,
                        self_collision=False,
                        physics_dt_us=1000,
                    ),
                ),
            ):
                with self.subTest(changed=changed):
                    with self.assertRaisesRegex(ValueError, "physics|re-prepare"):
                        verify_preparation(changed, p / "simulation.json")

    def test_model_limits_never_guess_from_run_safety(self):
        import xml.etree.ElementTree as ET

        from prepare_simulation_asset import _model_limits

        names = ["a", "b"]
        movable = {
            "a": ET.fromstring(
                '<joint name="a"><limit velocity="3" effort="4"/></joint>'
            ),
            "b": ET.fromstring('<joint name="b"><limit velocity="0"/></joint>'),
        }
        with self.assertRaisesRegex(ValueError, "pass --model"):
            _model_limits(names, movable, {})
        reference = {"b": dict(velocity_limit=5, torque_limit=6)}
        self.assertEqual(_model_limits(names, movable, reference), [(3, 4), (5, 6)])
        with self.assertRaisesRegex(ValueError, "positive velocity_limit"):
            _model_limits(names, movable, {"b": {}})

    def test_ascii_mesh_conversion_preserves_vertices(self):
        import struct

        from simulation.assets import binary_stl

        text = b"solid test\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid test\n"
        data = binary_stl(text)
        self.assertEqual(len(data), 134)
        self.assertEqual(struct.unpack_from("<I", data, 80)[0], 1)
        self.assertEqual(
            struct.unpack_from("<12fH", data, 84)[3:12], (0, 0, 0, 1, 0, 0, 0, 1, 0)
        )

    def test_large_stl_to_obj_preserves_triangle(self):
        import struct

        from simulation.assets import stl_obj

        data = (
            b"0" * 80
            + struct.pack("<I", 1)
            + struct.pack("<12fH", 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0)
        )
        self.assertEqual(
            stl_obj(data).splitlines(), ["v 0 0 0", "v 1 0 0", "v 0 1 0", "f 1 2 3"]
        )

    def test_binding_rejects_changed_asset_policy_and_engine(self):
        import json
        from unittest.mock import patch

        from simulation.assets import closure, sha256, verify_binding

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            model = p / "robot.xml"
            policy = p / "policy.onnx"
            model.write_text("<mujoco/>")
            policy.write_bytes(b"policy bytes")
            manifest = dict(
                prepared_closure=closure(model), policy_sha256=sha256(policy)
            )
            model.with_suffix(".manifest.json").write_text(json.dumps(manifest))
            n = dict(
                engine_digest="e" * 64,
                engine_config=dict(model_path=str(model)),
                asset_digest=manifest["prepared_closure"]["digest"],
                policy_path=str(policy),
            )
            with patch(
                "simulation.assets.engine_identity", return_value=("e" * 64, {})
            ):
                verify_binding(n)
                n["engine_digest"] = "a" * 64
                with self.assertRaisesRegex(ValueError, "engine digest"):
                    verify_binding(n)
                n["engine_digest"] = "e" * 64
                policy.write_bytes(b"changed policy")
                with self.assertRaisesRegex(ValueError, "policy digest"):
                    verify_binding(n)
                policy.write_bytes(b"policy bytes")
                model.write_text('<mujoco model="changed"/>')
                with self.assertRaisesRegex(ValueError, "asset closure"):
                    verify_binding(n)

    def test_bound_geometry_without_local_policy_still_checks_engine_and_asset(self):
        import json
        from unittest.mock import patch

        from simulation.assets import closure, verify_binding

        with tempfile.TemporaryDirectory() as d:
            model = Path(d) / "robot.xml"
            model.write_text("<mujoco/>")
            prepared = closure(model)
            model.with_suffix(".manifest.json").write_text(
                json.dumps(dict(prepared_closure=prepared, policy_sha256="a" * 64))
            )
            normalized = dict(
                engine_digest="e" * 64,
                engine_config=dict(model_path=str(model)),
                asset_digest=prepared["digest"],
                policy_path="",
            )
            with patch(
                "simulation.assets.engine_identity", return_value=("e" * 64, {})
            ):
                evidence = verify_binding(normalized)
                self.assertIsNone(evidence["policy_sha256"])
                self.assertEqual(evidence["admitted_policy_sha256"], [])
                with self.assertRaisesRegex(ValueError, "engine digest"):
                    verify_binding(dict(normalized, engine_digest="f" * 64))
                model.write_text('<mujoco model="changed"/>')
                with self.assertRaisesRegex(ValueError, "asset closure"):
                    verify_binding(normalized)

    def test_assetdir_decoy_never_attested_even_after_loaded_mesh_mutation(self):
        import hashlib
        import json
        from unittest.mock import patch

        from simulation.assets import closure, sha256, verify_binding

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / "assets").mkdir()
            model = p / "robot.xml"
            policy = p / "policy.onnx"
            model.write_text(
                '<mujoco><compiler assetdir="assets"/><asset><mesh file="shape.obj"/></asset></mujoco>'
            )
            (p / "shape.obj").write_bytes(b"decoy")
            actual = p / "assets/shape.obj"
            actual.write_bytes(b"actual loaded mesh")
            policy.write_bytes(b"policy")
            # Exact vulnerable legacy attestation; do not call fixed closure to build it.
            files = {name: sha256(p / name) for name in ("robot.xml", "shape.obj")}
            digest = hashlib.sha256(
                json.dumps(files, sort_keys=True, separators=(",", ":")).encode()
            ).hexdigest()
            model.with_suffix(".manifest.json").write_text(
                json.dumps(
                    dict(
                        prepared_closure=dict(files=files, digest=digest),
                        policy_sha256=sha256(policy),
                    )
                )
            )
            n = dict(
                engine_digest="e" * 64,
                engine_config=dict(model_path=str(model)),
                asset_digest=digest,
                policy_path=str(policy),
            )
            for changed in (False, True):
                if changed:
                    actual.write_bytes(b"CHANGED actual loaded mesh")
                with self.subTest(changed=changed, entry="closure"):
                    with self.assertRaisesRegex(ValueError, "unsupported.*resolution"):
                        closure(model)
                with self.subTest(changed=changed, entry="verify_binding"):
                    with patch(
                        "simulation.assets.engine_identity", return_value=("e" * 64, {})
                    ):
                        with self.assertRaisesRegex(
                            ValueError, "unsupported.*resolution"
                        ):
                            verify_binding(n)

    def test_include_compiler_resolution_is_explicitly_fail_closed(self):
        from simulation.assets import closure

        cases = [
            ('<compiler meshdir="assets"/>', ""),
            ('<compiler texturedir="assets"/>', ""),
            ("", '<compiler meshdir="assets"/>'),
            ("", '<compiler texturedir="assets"/>'),
            ("", '<compiler assetdir="assets"/>'),
            ('<compiler strippath="true"/>', ""),
        ]
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / "assets").mkdir()
            (p / "shape.obj").write_bytes(b"decoy")
            (p / "assets/shape.obj").write_bytes(b"actual")
            for top, part in cases:
                (p / "robot.xml").write_text(
                    "<mujoco>" + top + '<include file="part.xml"/></mujoco>'
                )
                (p / "part.xml").write_text(
                    "<mujoco>"
                    + part
                    + '<asset><mesh file="shape.obj"/></asset></mujoco>'
                )
                with self.subTest(top=top, part=part):
                    with self.assertRaisesRegex(ValueError, "unsupported.*resolution"):
                        closure(p / "robot.xml")
            (p / "sub").mkdir()
            (p / "sub/part.xml").write_text(
                '<mujoco><asset><mesh file="shape.obj"/></asset></mujoco>'
            )
            (p / "sub/shape.obj").write_bytes(b"another decoy")
            (p / "robot.xml").write_text(
                '<mujoco><include file="sub/part.xml"/></mujoco>'
            )
            with self.assertRaisesRegex(ValueError, "unsupported.*resolution"):
                closure(p / "robot.xml")

    def test_other_dependency_resolution_not_silently_ignored(self):
        from simulation.assets import closure

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / "child.xml").write_text("<mujoco/>")
            (p / "face.png").write_bytes(b"face")
            for asset in (
                '<model file="child.xml"/>',
                '<texture fileleft="face.png"/>',
            ):
                (p / "robot.xml").write_text(
                    "<mujoco><asset>" + asset + "</asset></mujoco>"
                )
                with self.subTest(asset=asset):
                    with self.assertRaisesRegex(ValueError, "unsupported.*resolution"):
                        closure(p / "robot.xml")

    def test_single_file_meshdir_still_hashes_loaded_mesh(self):
        from simulation.assets import closure

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            (p / "assets").mkdir()
            (p / "shape.obj").write_bytes(b"decoy")
            actual = p / "assets/shape.obj"
            actual.write_bytes(b"first")
            (p / "robot.xml").write_text(
                '<mujoco><compiler meshdir="assets"/><asset><mesh file="shape.obj"/></asset></mujoco>'
            )
            first = closure(p / "robot.xml")
            self.assertEqual(set(first["files"]), {"robot.xml", "assets/shape.obj"})
            actual.write_bytes(b"changed")
            self.assertNotEqual(first["digest"], closure(p / "robot.xml")["digest"])

    def test_collision_support_uses_primitive_geometry_not_last_mesh(self):
        from simulation.assets import collision_support_z

        identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
        # The v3 foot is a box, not a mesh: its lowest face is the half-extent
        # below the geom centre, never another geom's mesh vertices.
        self.assertAlmostEqual(
            collision_support_z(
                "box", (0.11, 0.04, 0.01), identity, (0.038, 0, 0.10349)
            ),
            0.09349,
        )
        # A primitive must never consume the last mesh's vertices as a fallback.
        self.assertAlmostEqual(
            collision_support_z(
                "box",
                (0.11, 0.04, 0.01),
                identity,
                (0.038, 0, 0.10349),
                ((-1, -1, -5),),
            ),
            0.09349,
        )
        self.assertAlmostEqual(
            collision_support_z("cylinder", (0.06, 0.09), identity, (0, 0, 0)), -0.09
        )
        self.assertAlmostEqual(
            collision_support_z("sphere", (0.05,), identity, (0, 0, 1)), 0.95
        )
        self.assertAlmostEqual(
            collision_support_z(
                "mesh", (0, 0, 0), identity, (0, 0, 1), ((0, 0, -0.2),)
            ),
            0.8,
        )
        root = 2**-0.5
        rotation = ((1, 0, 0), (0, root, -root), (0, root, root))
        self.assertAlmostEqual(
            collision_support_z("box", (1, 2, 3), rotation, (0, 0, 0)), -5 * root
        )
        self.assertAlmostEqual(
            collision_support_z("cylinder", (0.06, 0.09), rotation, (0, 0, 1)),
            1 - 0.15 * root,
        )
        self.assertAlmostEqual(
            collision_support_z(
                "mesh",
                (0, 0, 0),
                rotation,
                (0, 0, 1),
                ((0, 1, 3), (0, -2, -1), (0.4, 0.3, 0.8)),
            ),
            1 - 3 * root,
        )
        with self.assertRaisesRegex(ValueError, "support geometry"):
            collision_support_z("plane", (1,), identity, (0, 0, 0))
        with self.assertRaisesRegex(ValueError, "no vertices"):
            collision_support_z("mesh", (0, 0, 0), identity, (0, 0, 0), ())

    def test_engine_layout_stays_logical_with_motor_policy_selection(self):
        import json

        from prepare_simulation_asset import _profile_policy_paths
        from simulation.layers import resolve

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            geometry = dict(
                rods=[
                    dict(
                        pivot=[0.03, y, 0.15],
                        crank_cos=[0.01, 0, 0],
                        crank_sin=[0, 0, 0.01],
                        foot_attachment=[0.04, y, 0],
                        length=0.15,
                        branch=1,
                    )
                    for y in (-0.02, 0.02)
                ],
                roll_origin=[0, 0, 0],
                seed=[0, 0],
            )
            binding = dict(
                name="ankle",
                actuators=["m0", "m1"],
                logical_joints=["j0", "j1"],
                mechanism="two_rod_ankle",
                geometry=geometry,
            )
            model = dict(
                schema_version=1,
                model_id="shared",
                revision="1",
                units=dict(position="rad", velocity="rad_s", torque="Nm"),
                joints=[
                    dict(
                        name=name,
                        position_min=-0.4,
                        position_max=0.4,
                        velocity_limit=10,
                        torque_limit=20,
                    )
                    for name in ("j0", "j1")
                ],
                parallel_bindings=[binding],
            )
            primary = root / "logical.onnx"
            alternate = root / "motor.onnx"
            primary.write_bytes(b"logical policy")
            alternate.write_bytes(b"motor policy")
            run = dict(
                schema_version=1,
                robot_instance="instance.json",
                parallel_control_space=dict(ankle="direct_motor"),
                parallel_control_profiles=[
                    dict(
                        selection=dict(ankle="direct_motor"),
                        overrides=dict(
                            application=dict(policy=dict(model_path=alternate.name))
                        ),
                    )
                ],
            )
            instance = dict(
                schema_version=1,
                robot_model="model.json",
                backend="sim",
                simulation="simulation.json",
            )
            simulation = dict(
                schema_version=1,
                engine="mujoco_warp",
                physics_dt_us=1000,
                model_path="robot.xml",
                parallel_channels=dict(
                    ankle=dict(feedback=["logical_joint"], torque="logical_joint")
                ),
            )
            for name, document in (
                ("model.json", model),
                ("run.json", run),
                ("instance.json", instance),
                ("simulation.json", simulation),
            ):
                (root / name).write_text(json.dumps(document))
            layers = resolve(root / "run.json")
            # The engine and its admitted stance remain natively logical even
            # though the SDK policy layout exposes the two motors.
            self.assertEqual(layers.joint_names(), ("j0", "j1"))
            self.assertEqual(layers.active_joint_names(), ("m0", "m1"))
            self.assertEqual(layers.model["parallel_bindings"], [binding])
            self.assertEqual(
                _profile_policy_paths(layers.run, layers.run_path),
                [alternate.resolve()],
            )
            from prepare_simulation_asset import _shared_engine_mapping

            self.assertEqual(
                _shared_engine_mapping(layers.model_path, ("j0", "j1")),
                [
                    dict(joint="j0", actuator="j0"),
                    dict(joint="j1", actuator="j1"),
                ],
            )
            self.assertIsNone(_shared_engine_mapping(None, ("j0", "j1")))

    def test_shared_preparation_uses_model_engine_order_for_reversed_policy(self):
        import json

        from prepare_simulation_asset import (
            _defaults_in_engine_order,
            _engine_joint_order,
            _shared_engine_mapping,
        )

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            model = root / "model.json"
            model.write_text(
                json.dumps(
                    dict(
                        joints=[dict(name="j0"), dict(name="j1")],
                        parallel_bindings=[dict(name="ankle")],
                    )
                )
            )
            policy_names = ["j1", "j0"]
            engine_names = _engine_joint_order(model, policy_names)
            self.assertEqual(engine_names, ["j0", "j1"])
            self.assertEqual(
                _defaults_in_engine_order(policy_names, [0.3, 0.1], engine_names),
                [0.1, 0.3],
            )
            self.assertEqual(
                _shared_engine_mapping(model, engine_names),
                [
                    dict(joint="j0", actuator="j0"),
                    dict(joint="j1", actuator="j1"),
                ],
            )
            legacy = root / "legacy.json"
            legacy.write_text(json.dumps(dict(joints=[dict(name="j0")])))
            self.assertEqual(_engine_joint_order(legacy, ["j0"]), ["j0"])

    def test_four_layer_prepare_realigns_policy_arrays_by_joint_name(self):
        import json
        from unittest.mock import patch

        from prepare_simulation_asset import prepare

        physics = dict(
            self_collision=False,
            foot_armature=0.01,
            leg_armature=0.01,
            joint_damping=0,
            joint_frictionloss=0,
            contact_friction=[1, 0.005, 0.0001],
            ground_clearance_m=0.002,
        )
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            urdf = root / "robot.urdf"
            urdf.write_text("<robot name='mock'/>")
            policy = root / "policy.onnx"
            policy.write_bytes(b"policy")
            profile = root / "simulation.json"
            profile.write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        engine="mujoco_warp",
                        physics_dt_us=1000,
                        physics=physics,
                    )
                )
            )
            run = json.loads((ROOT / "config/fake/run.json").read_text())
            run["application"]["initialization"].pop("target_position")
            run["application"]["initialization"].pop("gains")
            run_path = root / "run.json"
            run_path.write_text(json.dumps(run))
            import hashlib

            contract = dict(
                source=dict(
                    asset_revision=hashlib.sha256(urdf.read_bytes()).hexdigest()
                ),
                action=dict(
                    joints=["test_right", "test_left"],
                    default_q=[0.2, 0.1],
                    kp=[20.0, 10.0],
                    kd=[2.0, 1.0],
                ),
            )
            output = root / "prepared"

            def fake_asset(*args, **kwargs):
                output.mkdir(parents=True)
                (output / "robot.xml").write_text("<mujoco/>")
                return dict(
                    path=output / "robot.xml",
                    model_id="mock",
                    names=["test_left", "test_right"],
                    urdf_limits={
                        "test_left": (-1.0, 1.0),
                        "test_right": (-1.0, 1.0),
                    },
                    physical_limits=[(10.0, 100.0), (20.0, 200.0)],
                    base_body="base",
                    imu_site="imu",
                    imu_body="base",
                    weld_name="support",
                    initial_base_position=[0, 0, 1],
                    initial_base_quaternion=[1, 0, 0, 0],
                    initial_joint_position={"test_left": 0.1, "test_right": 0.2},
                    joint_mapping={
                        "test_left": dict(joint="test_left", actuator="test_left"),
                        "test_right": dict(joint="test_right", actuator="test_right"),
                    },
                    asset_sha256="a" * 64,
                    engine_sha256="e" * 64,
                    manifest=dict(physical_profile=dict(physics, physics_dt_us=1000)),
                )

            with (
                patch(
                    "prepare_simulation_asset.subprocess.check_output",
                    return_value=json.dumps(contract).encode(),
                ),
                patch(
                    "prepare_simulation_asset._prepare_asset", side_effect=fake_asset
                ),
            ):
                result = prepare(
                    urdf,
                    policy,
                    output,
                    run_path,
                    profile,
                    "/unused",
                )
            prepared_run = json.loads(Path(result).read_text())
            prepared_model = json.loads((output / "model.json").read_text())
            initialization = prepared_run["application"]["initialization"]
            self.assertEqual(
                initialization["target_position"],
                {"test_left": 0.1, "test_right": 0.2},
            )
            self.assertEqual(
                initialization["gains"]["test_left"], dict(kp=10.0, kd=1.0)
            )
            self.assertEqual(
                initialization["gains"]["test_right"], dict(kp=20.0, kd=2.0)
            )
            joints = {joint["name"]: joint for joint in prepared_model["joints"]}
            self.assertEqual(joints["test_left"]["velocity_limit"], 10.0)
            self.assertEqual(joints["test_left"]["torque_limit"], 100.0)
            self.assertEqual(joints["test_right"]["velocity_limit"], 20.0)
            self.assertEqual(joints["test_right"]["torque_limit"], 200.0)

    def test_manifest_admits_only_exact_provisioned_policy_digests(self):
        import json
        from unittest.mock import patch

        from simulation.assets import (
            admit_policy_sha256,
            closure,
            sha256,
            verify_binding,
        )

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            model = root / "robot.xml"
            primary = root / "logical.onnx"
            alternate = root / "motor.onnx"
            unknown = root / "unknown.onnx"
            model.write_text("<mujoco/>")
            primary.write_bytes(b"logical policy")
            alternate.write_bytes(b"motor policy")
            unknown.write_bytes(b"unbound policy")
            manifest = dict(
                prepared_closure=closure(model),
                policy_sha256=sha256(primary),
                policy_sha256_alternates=[sha256(alternate)],
                engine_mapping=[
                    dict(joint="j0", actuator="j0"),
                    dict(joint="j1", actuator="j1"),
                ],
            )
            model.with_suffix(".manifest.json").write_text(json.dumps(manifest))
            normalized = dict(
                engine_digest="e" * 64,
                engine_config=dict(
                    model_path=str(model),
                    joint_names=["j0", "j1"],
                    actuator_names=["j0", "j1"],
                ),
                asset_digest=manifest["prepared_closure"]["digest"],
                policy_path=str(primary),
            )
            with patch(
                "simulation.assets.engine_identity", return_value=("e" * 64, {})
            ):
                verify_binding(normalized)
                normalized["policy_path"] = str(alternate)
                verify_binding(normalized)
                normalized["policy_path"] = str(unknown)
                with self.assertRaisesRegex(ValueError, "policy digest"):
                    verify_binding(normalized)
                normalized["policy_path"] = str(alternate)
                swapped = dict(normalized["engine_config"])
                swapped["joint_names"] = ["j1", "j0"]
                normalized["engine_config"] = swapped
                with self.assertRaisesRegex(ValueError, "engine mapping"):
                    verify_binding(normalized)
                normalized["engine_config"] = dict(
                    normalized["engine_config"],
                    joint_names=["j0", "j1"],
                )
                # The old single-hash manifest remains valid and never admits
                # an alternate it did not bind.
                del manifest["policy_sha256_alternates"]
                del manifest["engine_mapping"]
                model.with_suffix(".manifest.json").write_text(json.dumps(manifest))
                normalized["policy_path"] = str(primary)
                verify_binding(normalized)
                normalized["policy_path"] = str(alternate)
                with self.assertRaisesRegex(ValueError, "policy digest"):
                    verify_binding(normalized)
            self.assertEqual(admit_policy_sha256(manifest, sha256(primary)), None)

    def test_launch_snapshot_preserves_shared_parallel_model_and_channels(self):
        import json

        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            urdf = root / "robot.urdf"
            urdf.write_text('<robot name="shared"><link name="base"/></robot>')
            policy = root / "policy.onnx"
            policy.write_bytes(b"policy")
            geometry = dict(
                rods=[
                    dict(
                        pivot=[0.03, y, 0.15],
                        crank_cos=[0.01, 0, 0],
                        crank_sin=[0, 0, 0.01],
                        foot_attachment=[0.04, y, 0],
                        length=0.15,
                        branch=1,
                    )
                    for y in (-0.02, 0.02)
                ],
                roll_origin=[0, 0, 0],
                seed=[0, 0],
            )
            binding = dict(
                name="ankle",
                actuators=["m0", "m1"],
                logical_joints=["j0", "j1"],
                mechanism="two_rod_ankle",
                geometry=geometry,
            )
            model = dict(
                schema_version=1,
                model_id="shared",
                revision="1",
                units=dict(position="rad", velocity="rad_s", torque="Nm"),
                joints=[
                    dict(
                        name=name,
                        position_min=-0.4,
                        position_max=0.4,
                        velocity_limit=10,
                        torque_limit=20,
                    )
                    for name in ("j0", "j1")
                ],
                parallel_bindings=[binding],
                urdf_path="robot.urdf",
                imu_link="base",
            )
            physics = dict(
                leg_armature=0.1,
                foot_armature=0.1,
                joint_damping=0,
                joint_frictionloss=0,
                contact_friction=[1, 0.005, 0.0001],
                ground_clearance_m=0,
                self_collision=False,
            )
            simulation = dict(
                schema_version=1,
                engine="mujoco_warp",
                physics_dt_us=1000,
                physics=physics,
            )
            profile_policy = root / "motor_policy.onnx"
            profile_policy.write_bytes(b"motor profile policy")
            run = dict(
                schema_version=1,
                robot_instance="instance.json",
                parallel_control_space=dict(ankle="direct_motor"),
                application=dict(policy=dict(model_path=policy.name)),
                parallel_control_profiles=[
                    dict(
                        selection=dict(ankle="direct_motor"),
                        overrides=dict(
                            application=dict(
                                policy=dict(model_path=profile_policy.name)
                            )
                        ),
                    )
                ],
            )
            instance = dict(
                schema_version=1,
                robot_model="model.json",
                backend="sim",
                simulation="simulation.json",
            )
            for name, document in (
                ("model.json", model),
                ("simulation.json", simulation),
                ("instance.json", instance),
                ("run.json", run),
            ):
                (root / name).write_text(json.dumps(document))

            def convert(
                source_urdf,
                source_policy,
                output,
                simulation_path,
                metadata_python,
                *,
                reference_model=None,
                imu_link=None,
            ):
                return dict(
                    source=dict(
                        engine="mujoco_warp",
                        physics_dt_us=1000,
                        physics=dict(
                            leg_armature=0.1,
                            foot_armature=0.1,
                            joint_damping=0,
                            joint_frictionloss=0,
                            contact_friction=[1, 0.005, 0.0001],
                            ground_clearance_m=0,
                            self_collision=False,
                        ),
                    ),
                    engine_sha256="e" * 64,
                    asset_sha256="a" * 64,
                    base_body="base",
                    imu_site="imu",
                    imu_body=imu_link,
                    weld_name="support",
                    initial_base_position=[0, 0, 1],
                    initial_base_quaternion=[1, 0, 0, 0],
                    initial_joint_position={"j0": 0.0, "j1": 0.1},
                    joint_mapping={
                        "j0": dict(joint="j0", actuator="m0"),
                        "j1": dict(joint="j1", actuator="m1"),
                    },
                )

            snapshot = prepare_snapshot(
                root / "run.json", metadata_python="/unused", converter=convert
            )
            private_model = json.loads((snapshot.directory / "model.json").read_text())
            private_simulation = json.loads(
                (snapshot.directory / "simulation.json").read_text()
            )
            # Sharing preserves the operator's model/geometry instead of
            # regenerating a stripped one-shot model.
            self.assertEqual(private_model["parallel_bindings"], [binding])
            self.assertEqual(list(private_simulation["joint_mapping"]), ["j0", "j1"])
            self.assertEqual(
                private_simulation["parallel_channels"],
                {
                    "ankle": {
                        "feedback": ["logical_joint"],
                        "torque": "logical_joint",
                    }
                },
            )
            self.assertEqual(
                private_simulation["initial_joint_position"], {"j0": 0.0, "j1": 0.1}
            )
            private_run = json.loads(snapshot.config.read_text())
            self.assertEqual(
                private_run["parallel_control_profiles"][0]["overrides"]["application"][
                    "policy"
                ]["model_path"],
                str(profile_policy.resolve()),
            )

            # An already-prepared simulation keeps its explicit declaration;
            # the launcher must not replace it with inferred logical channels.
            explicit = dict(
                simulation,
                model_path="prepared.xml",
                parallel_channels={
                    "ankle": {
                        "feedback": ["logical_joint"],
                        "torque": "logical_joint",
                    }
                },
            )
            (root / "simulation.json").write_text(json.dumps(explicit))
            staged = prepare_snapshot(
                root / "run.json", metadata_python="/unused", converter=convert
            )
            staged_simulation = json.loads(
                (staged.directory / "simulation.json").read_text()
            )
            self.assertEqual(
                staged_simulation["parallel_channels"], explicit["parallel_channels"]
            )
            # A prepared motor/dual declaration is rejected before staging,
            # rather than hidden by inferred capabilities.
            unsupported = dict(
                explicit,
                parallel_channels={
                    "ankle": {
                        "feedback": ["logical_joint", "actuator"],
                        "torque": "actuator",
                    }
                },
            )
            (root / "simulation.json").write_text(json.dumps(unsupported))
            with self.assertRaisesRegex(ValueError, "logical feedback"):
                prepare_snapshot(
                    root / "run.json", metadata_python="/unused", converter=convert
                )

    def test_prepared_launch_resolves_selected_profile_policy(self):
        import json

        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "robot.urdf").write_text(
                '<robot name="shared"><link name="base"/></robot>'
            )
            selected = root / "selected_policy.onnx"
            selected.write_bytes(b"selected profile policy")
            model = dict(
                schema_version=1,
                model_id="m",
                revision="1",
                units=dict(position="rad", velocity="rad_s", torque="Nm"),
                joints=[
                    dict(
                        name="j0",
                        position_min=-1,
                        position_max=1,
                        velocity_limit=1,
                        torque_limit=1,
                    )
                ],
                urdf_path="robot.urdf",
                imu_link="base",
            )
            channels = {
                "ankle": {
                    "feedback": ["logical_joint"],
                    "torque": "logical_joint",
                }
            }
            simulation = dict(
                schema_version=1,
                engine="mujoco_warp",
                physics_dt_us=1000,
                model_path="prepared.xml",
                parallel_channels=channels,
            )
            run = dict(
                schema_version=1,
                robot_instance="instance.json",
                parallel_control_space=dict(ankle="direct_motor"),
                application=dict(policy=dict(model_path=None)),
                parallel_control_profiles=[
                    dict(
                        selection=dict(ankle="direct_motor"),
                        overrides=dict(
                            application=dict(
                                policy=dict(
                                    model_path=selected.name,
                                    inference_timeout_us=100000,
                                )
                            )
                        ),
                    )
                ],
            )
            instance = dict(
                schema_version=1,
                robot_model="model.json",
                backend="sim",
                simulation="simulation.json",
            )
            for name, document in (
                ("model.json", model),
                ("simulation.json", simulation),
                ("instance.json", instance),
                ("run.json", run),
            ):
                (root / name).write_text(json.dumps(document))

            def unexpected_conversion(*args, **kwargs):
                raise AssertionError("an already prepared asset was converted")

            snapshot = prepare_snapshot(
                root / "run.json",
                metadata_python="/unused",
                converter=unexpected_conversion,
            )
            private_run = json.loads(snapshot.config.read_text())
            # The base policy stays absent; the selected exact profile owns the
            # effective policy and its relative path is pinned to the original
            # run document.
            self.assertIsNone(private_run["application"]["policy"]["model_path"])
            self.assertEqual(
                private_run["parallel_control_profiles"][0]["overrides"]["application"][
                    "policy"
                ]["model_path"],
                str(selected.resolve()),
            )
            self.assertTrue((snapshot.directory / "simulation.json").is_file())

            # Conversion still needs the logical base policy for its manifest
            # attestation even when a selected profile names another file.
            (root / "simulation.json").write_text(
                json.dumps(
                    dict(
                        schema_version=1,
                        engine="mujoco_warp",
                        physics_dt_us=1000,
                    )
                )
            )
            with self.assertRaisesRegex(
                ValueError, "requires application.policy.model_path"
            ):
                prepare_snapshot(
                    root / "run.json",
                    metadata_python="/unused",
                    converter=unexpected_conversion,
                )

    def test_prepared_launch_without_profiles_uses_base_policy(self):
        import json

        from simulation.model_launch import prepare_snapshot

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "robot.urdf").write_text(
                '<robot name="shared"><link name="base"/></robot>'
            )
            policy = root / "base_policy.onnx"
            policy.write_bytes(b"base policy")
            model = dict(
                schema_version=1,
                model_id="m",
                revision="1",
                units=dict(position="rad", velocity="rad_s", torque="Nm"),
                joints=[
                    dict(
                        name="j0",
                        position_min=-1,
                        position_max=1,
                        velocity_limit=1,
                        torque_limit=1,
                    )
                ],
                urdf_path="robot.urdf",
                imu_link="base",
            )
            simulation = dict(
                schema_version=1,
                engine="mujoco_warp",
                physics_dt_us=1000,
                model_path="prepared.xml",
            )
            run = dict(
                schema_version=1,
                robot_instance="instance.json",
                parallel_control_space=dict(ankle="direct_motor"),
                application=dict(policy=dict(model_path=policy.name)),
            )
            instance = dict(
                schema_version=1,
                robot_model="model.json",
                backend="sim",
                simulation="simulation.json",
            )
            for name, document in (
                ("model.json", model),
                ("simulation.json", simulation),
                ("instance.json", instance),
                ("run.json", run),
            ):
                (root / name).write_text(json.dumps(document))

            def unexpected_conversion(*args, **kwargs):
                raise AssertionError("an already prepared asset was converted")

            # A direct-motor selection without the optional profiles key is a
            # valid run and keeps the base policy, exactly as the C++ loader
            # does before it consults any profile.
            snapshot = prepare_snapshot(
                root / "run.json",
                metadata_python="/unused",
                converter=unexpected_conversion,
            )
            private_run = json.loads(snapshot.config.read_text())
            self.assertNotIn("parallel_control_profiles", private_run)
            self.assertEqual(
                private_run["application"]["policy"]["model_path"],
                str(policy.resolve()),
            )

    def test_offline_resolver_loads_external_simulation_only(self):
        import json

        from simulation.layers import LayerError, resolve

        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            model = dict(
                schema_version=1,
                model_id="m",
                revision="1",
                units=dict(position="rad", velocity="rad_s", torque="Nm"),
                joints=[
                    dict(
                        name="j",
                        position_min=-1,
                        position_max=1,
                        velocity_limit=1,
                        torque_limit=1,
                    )
                ],
            )
            run = dict(
                schema_version=1,
                robot_instance="instance.json",
                joint_position_limits={"j": dict(min=-0.5, max=0.5)},
            )
            instance = dict(schema_version=1, robot_model="model.json", backend="sim")
            simulation = dict(
                schema_version=1,
                engine="mujoco_warp",
                physics_dt_us=1000,
                model_path="asset/robot.xml",
            )
            (p / "model.json").write_text(json.dumps(model))
            (p / "simulation.json").write_text(json.dumps(simulation))
            (p / "instance.json").write_text(
                json.dumps(dict(instance, simulation="simulation.json"))
            )
            (p / "run.json").write_text(json.dumps(run))
            layers = resolve(p / "run.json")
            self.assertEqual(layers.backend, "sim")
            self.assertEqual(layers.simulation, simulation)
            self.assertEqual(
                layers.simulation_model_path(), (p / "asset/robot.xml").resolve()
            )
            self.assertEqual(
                layers.joint_position_bounds(),
                [dict(name="j", position_min=-0.5, position_max=0.5)],
            )
            (p / "instance.json").write_text(
                json.dumps(dict(instance, simulation=simulation))
            )
            with self.assertRaisesRegex(LayerError, "embeds a simulation"):
                resolve(p / "run.json")
            (p / "instance.json").write_text(json.dumps(instance))
            with self.assertRaisesRegex(LayerError, "must declare a simulation"):
                resolve(p / "run.json")
            (p / "run.json").write_text(json.dumps(dict(run, simulation=simulation)))
            with self.assertRaisesRegex(LayerError, "retired layout"):
                resolve(p / "run.json")


if __name__ == "__main__":
    unittest.main()
