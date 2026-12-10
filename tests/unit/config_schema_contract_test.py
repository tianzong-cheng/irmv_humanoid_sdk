#!/usr/bin/env python3
"""Structural contract of the four configuration schemas and the shipped Fake
layers.

Usage: config_schema_contract_test.py <schema/run.json> <fake/run.json>

The remaining schemas and fixtures are read from the same directories, so one
invocation checks the whole layer set: run -> instance -> model, and the
simulation document a Sim instance references.
"""

import json
import re
import sys
from decimal import Decimal
from pathlib import Path

FORMAT_NAME = "irmv-joint-name"


def accepts_joint_name(value: object) -> bool:
    return isinstance(value, str) and 1 <= len(value.encode("utf-8")) <= 64


def schema_accepts_positive_time(token: str) -> bool:
    value = json.loads(token, parse_float=Decimal, parse_int=Decimal)
    return (
        value.is_finite()
        and value == value.to_integral_value()
        and Decimal(1) <= value <= Decimal(2**64 - 1)
    )


def load(path: Path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def instance_backend_rejections(schema: dict, document: dict) -> list[str]:
    """Evaluate the instance's backend conditionals exactly as stated.

    Only the required/forbidden-field part of each `then` branch is evaluated;
    the witness documents below already satisfy the unconditional shape rules.
    """
    for rule in schema["allOf"]:
        condition = rule["if"]
        if not all(
            key in document and ("const" not in sub or document[key] == sub["const"])
            for key, sub in condition["properties"].items()
        ):
            continue
        then = rule["then"]
        missing = [key for key in then.get("required", []) if key not in document]
        forbidden = [
            key
            for key, allowed in then.get("properties", {}).items()
            if allowed is False and key in document
        ]
        return missing + forbidden
    return []


def main() -> int:
    schema_path = Path(sys.argv[1])
    fixture_path = Path(sys.argv[2])
    schema_dir = schema_path.parent
    fixture_dir = fixture_path.parent
    schemas = {
        name: load(schema_dir / f"{name}.json")
        for name in ("run", "instance", "model", "simulation")
    }
    fixtures = {
        name: load(fixture_dir / f"{name}.json")
        for name in ("run", "instance", "model")
    }
    run = schemas["run"]
    instance = schemas["instance"]
    model = schemas["model"]
    simulation = schemas["simulation"]

    for name, schema in schemas.items():
        assert schema["type"] == "object", name
        assert schema["additionalProperties"] is False, name
        assert schema["properties"]["schema_version"] == {"const": 1}, name

    # The shared custom formats: 1..64 UTF-8 bytes, and positive integral
    # microsecond counts whose maximum is one uint64.
    for name in ("run", "instance", "model", "simulation"):
        joint_name = schemas[name]["$defs"]["jointName"]
        assert joint_name["type"] == "string", name
        assert joint_name["format"] == FORMAT_NAME, name
    for name in ("run", "simulation"):
        assert schemas[name]["$defs"]["positiveTimeUs"] == {
            "type": "integer",
            "minimum": 1,
            "maximum": 2**64 - 1,
        }, name

    # The run layer owns this run: identity by reference, narrowing maps and
    # runtime settings. Backend, deployment and simulation moved out.
    assert "backend" not in run["properties"]
    assert "deployment" not in run["properties"]
    assert "simulation" not in run["properties"]
    assert "robot" not in run["properties"]
    reference = run["properties"]["robot_instance"]
    assert reference["type"] == "string"
    assert re.fullmatch(reference["pattern"], "unit/instance.json")
    assert re.fullmatch(reference["pattern"], "/unit/instance.json")
    assert not re.fullmatch(reference["pattern"], "unit\x00/instance.json")
    assert "robot_instance" in run["required"]
    fixture_run = fixtures["run"]
    for key in ("backend", "deployment", "simulation"):
        assert key not in fixture_run
    assert isinstance(fixture_run["robot_instance"], str)
    assert fixture_run["robot_instance"]
    assert not fixture_run["robot_instance"].startswith("/")
    assert "\x00" not in fixture_run["robot_instance"]

    rotate_bytes = run["properties"]["telemetry"]["properties"]["rotate_bytes"]
    assert rotate_bytes == {"$ref": "#/$defs/positiveTimeUs"}
    level = run["properties"]["telemetry"]["properties"]["level"]
    assert level == {"enum": ["TRACE", "DEBUG", "INFO", "WARNING", "ERROR", "FATAL"]}
    assert fixture_run["telemetry"]["level"] in level["enum"]

    # In-session slew bounds are an optional all-or-nothing section: absence is
    # the disabled state, so it must not join the required list.
    safety = run["properties"]["runtime"]["properties"]["safety"]
    assert safety["additionalProperties"] is False
    assert set(safety["required"]) == {
        "joint_velocity_limits",
        "torque_limits",
        "target_velocity_limits",
        "command_limits",
        "timeouts",
    }
    assert "command_slew_limits" not in safety["required"]
    slew = safety["properties"]["command_slew_limits"]
    assert set(slew["required"]) == {
        "position_rate",
        "velocity_rate",
        "torque_rate",
    }
    assert set(slew["properties"]) == set(slew["required"])
    assert slew["additionalProperties"] is False
    for name in slew["required"]:
        assert slew["properties"][name]["$ref"] == "#/$defs/positiveJointMap"

    limits = run["properties"]["joint_position_limits"]
    assert limits["propertyNames"] == {"$ref": "#/$defs/jointName"}
    index_limit = limits["additionalProperties"]
    assert set(index_limit["required"]) == {"min", "max"}
    assert index_limit["additionalProperties"] is False
    spaces = run["properties"]["parallel_control_space"]
    assert spaces["propertyNames"] == {"$ref": "#/$defs/jointName"}
    assert spaces["additionalProperties"] == {"enum": ["direct_motor", "logical_joint"]}
    skew = run["properties"]["parallel_feedback_skew_us"]
    assert skew["propertyNames"] == {"$ref": "#/$defs/jointName"}
    assert skew["additionalProperties"] == {"$ref": "#/$defs/positiveTimeUs"}
    profiles = run["properties"]["parallel_control_profiles"]
    assert profiles["type"] == "array"
    entry = profiles["items"]
    assert entry["additionalProperties"] is False
    assert set(entry["required"]) == {"selection", "overrides"}
    assert set(entry["properties"]["selection"]["additionalProperties"]["enum"]) == {
        "direct_motor",
        "logical_joint",
    }
    overrides = entry["properties"]["overrides"]
    assert overrides["additionalProperties"] is False
    assert set(overrides["properties"]) == {
        "joint_position_limits",
        "runtime",
        "application",
    }
    assert set(overrides["properties"]["runtime"]["properties"]) == {
        "damping",
        "safety",
        "continuity",
    }
    assert set(overrides["properties"]["application"]["properties"]) == {
        "initialization",
        "policy",
    }

    # The instance is the only layer that names the backend; a Real unit owns
    # device bindings and encoder zeros, a Sim unit owns the simulation
    # reference and may also carry Real's wiring, and a Fake unit owns neither.
    assert instance["properties"]["backend"]["enum"] == ["fake", "real", "sim"]
    assert "backend" in instance["required"]
    model_reference = instance["properties"]["robot_model"]
    simulation_reference = instance["properties"]["simulation"]
    for reference in (model_reference, simulation_reference):
        assert reference["type"] == "string"
        assert re.fullmatch(reference["pattern"], "unit/layer.json")
        assert re.fullmatch(reference["pattern"], "/unit/layer.json")
        assert not re.fullmatch(reference["pattern"], "unit\x00/layer.json")
    rules = {
        rule["if"]["properties"]["backend"]["const"]: rule["then"]
        for rule in instance["allOf"]
    }
    assert rules["real"]["required"] == ["buses", "actuators"]
    assert rules["real"]["properties"]["simulation"] is False
    assert rules["sim"]["required"] == ["simulation"]
    # Sim accepts the Real wiring fields and the loader drops them before
    # validation, so no schema branch may forbid them for a Sim instance.
    for key in ("buses", "actuators", "imu"):
        assert key not in rules["sim"].get("properties", {}), key
    for key in ("simulation", "buses", "actuators", "imu"):
        assert rules["fake"]["properties"][key] is False, key

    # Witnesses for the three backend outcomes. A full Real wiring set is
    # accepted on Sim; Real still refuses to load without buses/actuators;
    # Fake still rejects every Real-only field. The loader side of "loads" is
    # covered by robot_layers_test's full Sim/Real/Fake documents.
    wiring = {
        "buses": {"can0": {"device_index": 0, "channel": 0}},
        "actuators": {"motor_a": {"encoder_offset": 0.0}},
        "imu": {"hardware_id": "USB VID:PID=0483:5740 SNR=sim0001"},
    }
    sim_wired = {
        "schema_version": 1,
        "robot_model": "model.json",
        "backend": "sim",
        "simulation": "simulation.json",
        **wiring,
    }
    assert instance_backend_rejections(instance, sim_wired) == []
    real_unwired = {
        "schema_version": 1,
        "robot_model": "model.json",
        "backend": "real",
    }
    assert set(instance_backend_rejections(instance, real_unwired)) == {
        "buses",
        "actuators",
    }
    fake_wired = {
        "schema_version": 1,
        "robot_model": "model.json",
        "backend": "fake",
        **wiring,
    }
    assert set(instance_backend_rejections(instance, fake_wired)) == {
        "buses",
        "actuators",
        "imu",
    }
    bus = instance["$defs"]["busBinding"]
    assert set(bus["required"]) == {"device_index", "channel"}
    assert bus["additionalProperties"] is False
    assert bus["properties"]["channel"]["maximum"] == 1
    calibration = instance["$defs"]["actuatorCalibration"]
    assert set(calibration["required"]) == {"encoder_offset"}
    assert calibration["additionalProperties"] is False
    assert set(instance["$defs"]["imu"]["required"]) == {"hardware_id"}
    fixture_instance = fixtures["instance"]
    assert fixture_instance["backend"] == "fake"
    for key in ("simulation", "buses", "actuators", "imu"):
        assert key not in fixture_instance

    # The model owns the fixed hardware composition: bus definitions without
    # the per-unit device binding, motor assignments without the encoder zero,
    # and only the IMU baud rate.
    parallel = model["$defs"]["parallelBinding"]
    assert set(parallel["required"]) == {
        "name",
        "actuators",
        "logical_joints",
        "mechanism",
        "geometry",
    }
    assert parallel["properties"]["mechanism"]["enum"] == ["two_rod_ankle"]
    assert "max_feedback_skew_us" not in parallel["properties"]
    bus_schema = model["$defs"]["bus"]
    assert set(bus_schema["required"]) == {
        "name",
        "device_type",
        "arbitration_bps",
        "data_bps",
        "iso_mode",
        "resistance_enabled",
    }
    assert "device_index" not in bus_schema["properties"]
    assert "channel" not in bus_schema["properties"]
    actuator = model["$defs"]["actuator"]
    assert set(actuator["required"]) == {
        "bus",
        "motor_id",
        "direction",
        "reduction_ratio",
        "torque_constant",
    }
    for key in ("position_min", "position_max", "velocity_limit", "torque_limit"):
        assert key in actuator["properties"], key
    limit_fields = {"position_min", "position_max", "velocity_limit", "torque_limit"}
    assert set(actuator["dependentRequired"]) == limit_fields
    for key, required in actuator["dependentRequired"].items():
        assert set(required) == limit_fields - {key}, key
    assert "encoder_offset" not in actuator["properties"]
    assert actuator["properties"]["motor_model"]["minLength"] == 1
    assert model["properties"]["imu"]["required"] == ["baudrate"]
    assert model["properties"]["imu"]["properties"].keys() == {"baudrate"}
    # Only the URDF pair is a shared model invariant. The loader ignores the
    # host wiring fields on Sim, so no dependency may relate them to buses or
    # actuators and reject a document the loader accepts.
    assert model["dependentRequired"] == {
        "urdf_path": ["imu_link"],
        "imu_link": ["urdf_path"],
    }
    for key in ("buses", "actuators", "imu", "parallel_bindings"):
        assert key not in model["dependentRequired"], key
    fixture_model = fixtures["model"]
    for key in ("buses", "actuators", "imu", "parallel_bindings"):
        assert key not in fixture_model

    # The simulation document is one flat layer: engine identity, timing,
    # socket, asset binding/mapping and optional preparation physics. It has no
    # second copy of physics_dt_us and no run/instance fields.
    assert simulation["properties"]["engine"] == {"const": "mujoco_warp"}
    assert simulation["properties"]["physics_dt_us"] == {
        "$ref": "#/$defs/positiveTimeUs"
    }
    assert simulation["properties"]["engine_sha256"]["pattern"] == "^[0-9a-f]{64}$"
    assert simulation["properties"]["asset_sha256"]["pattern"] == "^[0-9a-f]{64}$"
    for key in ("host_startup_timeout_us", "host_phase_timeout_us"):
        assert simulation["properties"][key]["maximum"] == 3600000000
        assert simulation["properties"][key]["minimum"] == 1
    for key in ("buses", "actuators", "robot_instance", "runtime"):
        assert key not in simulation["properties"]
    physics = simulation["$defs"]["physics"]
    assert physics["additionalProperties"] is False
    assert set(physics["required"]) == {
        "leg_armature",
        "foot_armature",
        "joint_damping",
        "joint_frictionloss",
        "contact_friction",
        "ground_clearance_m",
        "self_collision",
    }
    assert set(physics["properties"]) == set(physics["required"]) | {
        "name",
        "note",
    }
    assert "physics_dt_us" not in physics["properties"]
    for key, count in (("initial_base_position", 3), ("initial_base_quaternion", 4)):
        assert simulation["properties"][key]["minItems"] == count
        assert simulation["properties"][key]["maxItems"] == count
    preparation = [
        rule
        for rule in simulation["allOf"]
        if rule["if"].get("not") == {"required": ["model_path"]}
    ]
    assert len(preparation) == 1
    preset = preparation[0]["then"]
    assert set(preset["required"]) == {"physics"}
    assert set(preset["properties"]) == {
        "schema_version",
        "engine",
        "physics_dt_us",
        "physics",
    }
    runnable = [
        rule
        for rule in simulation["allOf"]
        if rule["if"].get("required") == ["model_path"]
    ]
    assert len(runnable) == 1
    assert set(runnable[0]["then"]["required"]) == {
        "socket_directory",
        "engine_sha256",
        "model_path",
        "asset_sha256",
        "base_body",
        "imu_site",
        "weld_name",
        "initial_base_position",
        "initial_base_quaternion",
        "initial_joint_position",
        "joint_mapping",
    }

    # The shipped preparation preset is the old physical profile with the
    # single top-level physics_dt_us and no runnable asset references.
    preset_path = schema_dir.parent / "simulation" / "simulation.json"
    if preset_path.is_file():
        document = load(preset_path)
        assert set(document) == {"schema_version", "engine", "physics_dt_us", "physics"}
        assert document["schema_version"] == 1
        assert document["engine"] == "mujoco_warp"
        assert set(document["physics"]) <= set(physics["properties"])
        assert set(physics["required"]) <= set(document["physics"])

    assert accepts_joint_name("a" * 64)
    assert not accepts_joint_name("a" * 65)
    assert accepts_joint_name("界" * 21)
    assert not accepts_joint_name("界" * 22)
    assert not accepts_joint_name("")
    assert schema_accepts_positive_time("18446744073709551615.0")
    assert schema_accepts_positive_time("1.8446744073709551615e19")
    assert not schema_accepts_positive_time("1.00000000000000001")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
