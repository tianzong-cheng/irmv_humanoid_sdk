# Hardware configuration

The deployment is described by three JSON documents, each with its own schema:

| Layer | File | Schema | Owns |
| --- | --- | --- | --- |
| Robot model | `robot-model-fake.json` | `robot-model.schema.json` | One revision of a robot model: joint topology and physical bounds, parallel-ankle geometry. No serial number, wiring, calibration or gains. |
| Robot instance | `robot-instance-fake.json` | `robot-instance.schema.json` | One physical unit: the model it is, CAN wiring and calibration, and (Sim only) the simulated asset and engine mapping. |
| Deployment | `sdk.json` | `sdk.schema.json` | This run: backend, control space, narrower limits, gains, policy, I/O, telemetry, DDS, and the simulation launch parameters. |

The deployment names `robot_instance`, the instance names `robot_model`, and each
relative path is resolved against the directory of the file that declares it.
Paths are not identity: the resolved data of all three layers is what the
configuration digest covers, so moving files without changing content does not
change `config_id`. There is no generic JSON merge and no fallback between
layers.

The shipped Fake deployment is installed as `sdk.json`,
`robot-instance-fake.json` and `robot-model-fake.json`. The repository also
contains test fixtures with arbitrary values; a production hardware file must be
written only from verified values (see `docs/hardware-migration.md`).

## No legacy single-file format

The old `robot` object inside the deployment is rejected, with a message naming
`robot_instance`. The three-layer files are not optional: Fake, Real and Sim all
load the same three layers, and there is no compatibility branch. `schema_version`
is 1 in all three documents.

## Model

The numbers in this illustrative example are not calibrated values.

```json
{
  "schema_version": 1,
  "model_id": "irmv-v3",
  "revision": "2026-11-candidate-1",
  "units": {"position": "rad", "velocity": "rad_s", "torque": "Nm"},
  "joints": [
    {"name": "left_ankle_a", "position_min": -2.0, "position_max": 2.0,
     "velocity_limit": 12.0, "torque_limit": 40.0},
    {"name": "left_ankle_b", "position_min": -2.0, "position_max": 2.0,
     "velocity_limit": 12.0, "torque_limit": 40.0},
    {"name": "left_ankle_pitch", "position_min": -0.8, "position_max": 0.8,
     "velocity_limit": 8.0, "torque_limit": 60.0},
    {"name": "left_ankle_roll", "position_min": -0.4, "position_max": 0.4,
     "velocity_limit": 8.0, "torque_limit": 60.0}
  ],
  "parallel_ankles": [
    {
      "name": "left_ankle",
      "ab": ["left_ankle_a", "left_ankle_b"],
      "pr": ["left_ankle_pitch", "left_ankle_roll"],
      "geometry": {
        "rods": [
          {
            "pivot": [0.0, 0.0, 0.0],
            "crank_cos": [0.01, 0.0, 0.0],
            "crank_sin": [0.0, 0.01, 0.0],
            "foot_attachment": [0.02, 0.0, 0.0],
            "length": 0.1,
            "branch": 1
          },
          {
            "pivot": [0.0, 0.0, 0.0],
            "crank_cos": [0.01, 0.0, 0.0],
            "crank_sin": [0.0, 0.01, 0.0],
            "foot_attachment": [-0.02, 0.0, 0.0],
            "length": 0.1,
            "branch": -1
          }
        ],
        "roll_origin": [0.0, 0.0, -0.02],
        "seed": [0.0, 0.0]
      },
      "max_feedback_skew_us": 2000
    }
  ]
}
```

Rules:

- `joints` may contain up to 128 entries and declares both logical spaces of a
  parallel ankle. Names are unique, `position_min < position_max`, and
  `velocity_limit` / `torque_limit` are positive physical requirements.
- `parallel_ankles` is optional and may contain up to 32 pairs. A pair's `ab`
  and `pr` each name exactly two distinct joints that are declared in `joints`
  exactly once across the model; `ab` is in rod order, `pr` is pitch then roll.
- Geometry is in metres in the model's neutral ankle frame: `pivot`,
  `crank_cos`, `crank_sin` and `foot_attachment` are three-number vectors,
  `length` is positive, `branch` is exactly `-1` or `1`, `roll_origin` is the
  offset from the pitch pivot to the roll pivot, and `seed` is the working-region
  PR seed.
- The calibrated AB interval of a parallel pair must lie inside `(-π, π)`.
  The solver uses one actuator revolution; a wrapped multi-turn calibration
  must be rebased before deployment.
- `max_feedback_skew_us` is the largest receive-stamp skew between the two
  actuator samples allowed to form one pair.

Geometry belongs to the model, not to the deployment: changing the mechanism
requires a new model revision, not tuning the robot file. The loader never falls
back to default geometry.

## Joint spaces AB and PR

- **AB** is the calibrated output shaft of each actuator: the two logical axes
  named by a pair's `ab`. AB commands are not transformed through the
  mechanism.
- **PR** is the ankle output: pitch and roll, named by `pr`. PR feedback is the
  closed-chain solution of the two actuator positions, PR velocity comes from
  `J * dq_pr = dq_ab`, and PR estimated torque is `Jᵀ * tau_ab`. A nonzero PR
  command is solved as `Jᵀ * tau_ab = tau_pr` on the same valid read.
- An independent (non-parallel) joint is a direct actuator/joint pair and keeps
  its existing PR behavior.

A deployment selects one space per pair with a top-level map whose size must
equal the model's pair count:

```json
"ankle_control_space": {"left_ankle": "pr"}
```

Every pair must have an entry when the model declares pairs; a pair without an
entry is an error, never an implicit default. The map is omitted or empty only
when the model has no pairs. Only a **Real** backend may use a parallel pair:
Fake and Sim instances must use a model without `parallel_ankles`.

The active runtime layout is filtered from `joints` in model order: for a pair
choosing AB the two `ab` names are active, for PR the two `pr` names are active;
all unpaired joints are active. The runtime DOF count must equal the physical
actuator count, and no active name may repeat. The `ab` names remain the
physical actuator names used by the instance and by maintenance addressing,
even when PR is the active logical space.

## Limits and safety

Each active logical joint resolves its bounds from the model first:

- `position_min` / `position_max` are physical requirements.
- `velocity_limit` / `torque_limit` are physical requirements.

The deployment may narrow, never widen them:

- Optional top-level `joint_position_limits` maps an active logical joint to
  `{"min": ..., "max": ...}`. The loader requires `min < max` and containment
  inside that joint's model range, and rejects names that are not active.
- `runtime.safety.joint_velocity_limits` and `runtime.safety.torque_limits`
  must cover the active logical joints exactly and may not exceed the model's
  per-joint requirements.
- For a PR pair, the PR joint bounds also define the allowed PR workspace. AB
  actuator position, velocity and torque limits come from the `ab` joints and
  are kept separately; neither space substitutes for the other.

Paired safety behavior on Real:

- A pair is usable only from two samples that are both valid, connected,
  within limits, fresh and no more than `max_feedback_skew_us` apart. Feedback
  preserves both receive stamps so the runtime can check pair age and causality,
  uses the lower frequency, and keeps the underlying hardware fault metadata.
- A missing, stale, over-skew, out-of-workspace, singular or failed-solve
  pair produces no valid feedback. Raw AB is never presented as PR, and a
  failed Jacobian is never reused.
- Nonzero output requires the current read's valid pair. If either actuator
  torque limit would be exceeded, the requested pair is scaled together,
  preserving direction. If a nonzero pair command cannot be transformed, the
  whole bus write is refused before any frame is submitted; the runtime's
  existing write-failure and zero-torque fallback then applies. An exact zero
  torque does not depend on geometry and is still delivered for an invalid
  pair.
- AB mode also checks the mechanism workspace, but never transforms the command
  through PR.

## Instance

A Fake instance is only its model reference:

```json
{"schema_version": 1, "robot_model": "robot-model-fake.json", "backend": "fake"}
```

A Real instance adds buses, the per-actuator calibration, and optionally the IMU:

```json
{
  "schema_version": 1,
  "robot_model": "robot-model.json",
  "backend": "real",
  "buses": [
    {"name": "can0", "device_type": 41, "device_index": 0, "channel": 0,
     "arbitration_bps": 1000000, "data_bps": 5000000,
     "iso_mode": true, "resistance_enabled": false}
  ],
  "imu": {"hardware_id": "VID_1234&PID_5678", "baudrate": 921600},
  "actuators": {
    "left_ankle_a": {
      "bus": "can0", "motor_id": 16, "direction": -1,
      "reduction_ratio": 22.64, "encoder_offset": 0.0,
      "torque_constant": 2.2
    }
  }
}
```

Actuator keys are physical names: an unpaired joint's own name, or a pair's
`ab` names. The map must name exactly the physical actuators of the active
layout, no more and no fewer. Each entry owns:

- `bus`: a bus declared in the same instance; names are configuration-local.
- `motor_id`: 1..31, unique per bus.
- `direction`: exactly `-1` or `1`.
- `reduction_ratio`: motor side / joint side, positive, applied exactly once.
- `encoder_offset`: rad at the joint output, the calibrated zero.
- `torque_constant`: N·m/A at the motor, positive.

`(device_type, device_index, channel)` is unique per instance, and `channel` is
0 or 1. The instance `backend` must equal the deployment `backend`. Real
requires `buses` and `actuators`; Fake and Sim forbid CAN/IMU fields. Real with
`runtime.imu_required=true` requires `imu`; Fake and Sim cannot declare one.

Simulation asset facts also belong to the instance, under `simulation`:
`model_path`, `asset_sha256`, `base_body`, `imu_site`, `weld_name` and
`joint_mapping` (active logical name → engine joint and actuator). The loader
requires exact joint-map completeness, unique engine joint/actuator names, and
resolves `model_path` against the instance file. Fake and Real forbid this
section. The launch parameters (`socket_directory`, `engine`, `engine_sha256`,
`physics_dt_us`, host timeouts, initial pose and `initial_joint_position`) stay
in the deployment's `simulation` section; `initial_joint_position` and
`joint_mapping` are keyed by the active logical layout.

## Calibration and asset ownership

- The **model** owns geometry, topology and physical requirements. It must not
  contain a serial number, a CAN address, a zero offset or a gain.
- The **instance** owns the unit's calibration and simulated asset identity.
  Calibration values must come from measurement on that unit; `direction`,
  `reduction_ratio`, `encoder_offset` and `torque_constant` are applied exactly
  once by the driver adapter.
- The **deployment** owns runtime and policy choices: active control space,
  narrower limits, damping, initialization, policy and I/O. It must not contain
  hardware facts or geometry.

Changing model geometry or instance calibration changes the configuration
identity; moving the files without changing content does not.

## Physical meaning and units

All protocol quantities are joint-output side: rad, rad/s, N·m, with kp in
N·m/rad and kd in N·m·s/rad. The adapter applies the conversion exactly once:

```
q         = direction * (position_rad - encoder_offset) / reduction_ratio
dq        = direction * speed_rad_s / reduction_ratio
tau_est   = direction * reduction_ratio * torque_constant * current_a
tau_motor = direction * tau_joint / reduction_ratio
```

`reduction_ratio` is motor side / joint side. Never divide by an internal ratio
a second time.

## Device ownership

Opening a device is not enabling it. `RuntimeIo::Open` only opens channels and
starts reception; the runtime explicitly enables each configured motor and then
sends an all-zero torque frame. `heartbeat-decode` never sends a frame at all,
and the load test enables only its explicitly selected motors.

The vendor send is synchronous. Its worst-case wait is not documented by the
vendor, so the control-period claim is a bench qualification item, not an
assumption of the host code.

The runtime and `irmv_maintenance` take an exclusive `flock` before opening a
device. The lock identity is the physical device `(device_type, device_index)`
and the IMU hardware id, not the configuration bus name. The default directory
is `/run/lock/irmv`; `IRMV_LOCK_DIR` overrides it. Install the directory with a
shared group, for example:

```
sudo install -d -m 0770 -g irmv /run/lock/irmv
```

The lock is advisory: it excludes the SDK processes that honour it, not an
unrelated program that opens the vendor device directly. Stop legacy tools
before starting the runtime.

## Freshness

Receive timestamps are host monotonic microseconds stamped when a complete
frame is parsed. Reading a cached snapshot never refreshes the stamp. The
upstream snapshot marks a sample invalid after its feedback timeout, and the
runtime applies the configured `timeouts.feedback_us` as well. Device ticks are
never compared with host time.

## IMU

The YIS driver carries `host_tick_us`, the host monotonic receive time of the
parsed frame. The upstream runtime I/O maps device `euler` (pitch, roll, yaw) to
the frozen `orientation_rpy` order (roll, pitch, yaw) and passes gyro in rad/s
and acceleration in m/s². If the build has no IMU backend, an `imu_present`
configuration fails to open rather than running without the required IMU.

## Validation and fixtures

The C++ loader validates the three layers and their cross-file rules; the JSON
Schemas describe the same structure for editors and independent validators.
`tests/support/hardware/real_two_joint.json` and other checked-in fixtures are
**test data**. Their ratios, directions, torque constants and geometry are
arbitrary and must never be copied to a robot. A runnable real configuration is
produced only after every value in `docs/hardware-migration.md` has a verified
source. No unverified production hardware file ships with the SDK.
