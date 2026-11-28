"""Actual SDK three-layer fixture, explicit domain224, generated test-only ONNX."""

import json
import shutil
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config_layers import write_robot  # noqa: E402

HERE = Path(__file__).resolve().parent


def policy_contract(root, offset=None):
    """The test-only ONNX deployment contract with this fixture's joint names."""

    fixture = json.loads(
        (root / "tests/support/deployment/valid_two_axis.json")
        .read_text()
        .replace('"left"', '"test_left"')
        .replace('"right"', '"test_right"')
    )
    for name in ("default_q", "offset", "scale"):
        fixture["action"][name] = [0.0, 0.0]
    for name in ("kp", "kd"):
        fixture["action"][name] = [1.0, 1.0]
    if offset is not None:
        fixture["action"]["offset"] = list(offset)
    return fixture


def model_document():
    """Physical bounds of the two fixture joints; runtime limits stay inside."""

    return {
        "schema_version": 1,
        "model_id": "irmv-simulation-fixture",
        "revision": "1",
        "units": {"position": "rad", "velocity": "rad_s", "torque": "Nm"},
        "joints": [
            {
                "name": name,
                "position_min": -2,
                "position_max": 2,
                "velocity_limit": 10,
                "torque_limit": 20,
            }
            for name in ("test_left", "test_right")
        ],
    }


def instance_document():
    """The simulation asset and SDK-to-engine mapping of the fixture unit."""

    return {
        "schema_version": 1,
        "robot_model": None,  # Replaced by write_robot with the generated name.
        "backend": "sim",
        "simulation": {
            "model_path": "free_base.xml",
            "asset_sha256": "b" * 64,
            "base_body": "base",
            "imu_site": "imu",
            "weld_name": "support",
            "joint_mapping": {
                "test_left": {"joint": "left", "actuator": "left"},
                "test_right": {"joint": "right", "actuator": "right"},
            },
        },
    }


def prepare(root, build, d, offset=None):
    """Write a complete deployment plus its generated policy model.

    The deployment references its robot instance and that instance references
    the robot model, each by a relative file name; `write_robot` places all
    three next to each other so a copied fixture keeps describing the same
    robot. The MuJoCo asset is copied beside the instance for the same reason.
    """

    cfg = json.loads((root / "config/sdk.json").read_text())
    cfg.update(deployment="simulation", backend="sim")
    cfg["dds"]["domain"] = 224
    cfg["telemetry"]["directory"] = str(d)
    cfg["simulation"] = dict(
        socket_directory=str(Path(d) / "run"),
        engine="mujoco_warp",
        engine_sha256="a" * 64,
        physics_dt_us=1000,
        initial_base_position=[0, 0, 1],
        initial_base_quaternion=[1, 0, 0, 0],
        initial_joint_position=dict(test_left=0, test_right=0),
    )
    shutil.copyfile(HERE / "free_base.xml", Path(d) / "free_base.xml")
    fixture = policy_contract(root, offset)
    contract_path = Path(d) / "deployment.json"
    contract_path.write_text(json.dumps(fixture))
    subprocess.run(
        [
            sys.executable,
            str(root / "tools/make_test_model.py"),
            str(Path(d) / "models"),
            str(contract_path),
        ],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    cfg["application"]["policy"]["model_path"] = str(Path(d) / "models/valid.onnx")
    cfg["application"]["initialization"]["trajectory"].update(
        duration_us=20000, stable_window_us=10000
    )
    config = Path(d) / "sdk with spaces.json"
    write_robot(config, cfg, model_document(), instance_document())
    return config
