# Hardware configuration

Start with `run.json`, which references `instance.json` through `robot_instance`.
The instance selects its backend and references `model.json` through
`robot_model`. A Sim instance also references `simulation.json`; it does not
need hardware bindings or calibration. Resolve each relative path against the
file declaring it.

| File | Owns |
| --- | --- |
| `run.json` | Active coordinates, running limits, gains, policy, I/O, telemetry and DDS. |
| `instance.json` | The model and backend of this instance, per-unit calibration and device binding, or the Sim configuration reference. |
| `model.json` | Joint topology, physical limits, geometry, fixed bus and motor assignments, motor specifications and installation direction; the robot description (`urdf_path`) and the link carrying the IMU (`imu_link`) shared by the Bench view and a Sim launch. |
| `simulation.json` | Sim-only asset bindings, physics and launch settings. |

Schemas are in `config/schema/`. The packaged Fake trio is in `etc/irmv/fake/`.
A Real installation needs verified model and instance values; test fixtures are
not production hardware configuration.

The robot description comes from the pinned
`deps/irmv-humanoid-v3-description` submodule
(`git submodule update --init deps/irmv-humanoid-v3-description`). The install
copies its URDF and only the meshes that URDF references to
`share/irmv/robot_description/`, keeping the ROS package layout: the URDF is
under `urdf/` and the referenced meshes under `meshes/`. An installed
`etc/irmv/model.json` therefore names
`../../share/irmv/robot_description/urdf/irmv_v3.urdf`. The source-tree
`config/irmv_lower/model.json` names the submodule path directly.

The policy ONNX is supplied by the operator, not committed. Put it at
`models/walk_261012_3k.onnx` before installing `config/irmv_lower`.
The source `application.policy.model_path` resolves relative to `run.json`
(an absolute path is also accepted). The [one-key installer](../packaging/README.md#one-key-installer)
copies the policy and writes the installed `run.json` with a relative path to
`share/irmv/policy/`. Bare `cmake --install` does not copy the policy.

Configuration identity covers resolved data, not the reference paths.

## No legacy single-file format

The old inline `robot` object and the former split Sim configuration are not
accepted. Declare `backend` only in the instance. `schema_version` is `1`.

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
      }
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
- `runtime.safety.command_limits` bounds one accepted tracking command:
  `kp`/`kd` maxima and a `tau_ff` maximum per joint. A command whose position
  target leaves that joint's limits, whose target velocity exceeds
  `target_velocity_limits`, whose gains exceed these maxima, or whose
  feed-forward torque exceeds `tau_ff` is rejected as `InvalidCommand`; it is
  never clamped or partially applied. `tau_ff` may not exceed the joint's
  `torque_limits`.
- `runtime.safety.command_slew_limits` is optional and disabled unless all
  three joint maps are present. When configured, it bounds a later frame of one
  authorized tracking context against the last accepted target and the runtime
  clock time elapsed since that target was accepted: `position_rate` (rad/s),
  `velocity_rate` (rad/s²) and `torque_rate` (N·m/s). Every frame the runtime
  processes in one tick shares the same committed baseline and interval, so
  several in-budget updates are accepted with the last one winning instead of
  their changes accumulating. The torque rate applies to
  the change of `kp*(q_target-q)+kd*(dq_target-dq)+tau_ff` between the candidate
  and the accepted target at the same measured feedback, so a gain-only or
  combined target/gain change cannot evade it. It bounds the command-induced
  torque step only, not feedback-induced or physical actuator torque. A frame
  outside any of the three bounds is rejected as `InvalidCommand`; it does not
  refresh the command deadline or advance the accepted target, and the owning
  session faults. This is opt-in: do not invent Real rates from torque limits
  or the control period, because the deployment must sign per-unit values
  first. Unlike this in-session bound, the separate
  `runtime.continuity.{position,velocity,torque}_delta` check applies only to
  the first frame when entering Tracking or changing authorization.
  `runtime.safety` is a closed object: an unknown or misspelled key is a
  configuration error, never a silently ignored bound.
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

A Fake instance needs no calibration:

```json
{"schema_version": 1, "robot_model": "model.json", "backend": "fake"}
```

A Real instance records the CAN device/channel for each model bus and the
measured encoder zero for each physical actuator. Its `buses` object is keyed
by model bus name and each binding supplies `device_index` and `channel`.
Its `actuators` object is keyed by physical actuator name and each entry supplies
`encoder_offset` in **rotor-side radians**. If an IMU is configured, the instance
supplies `imu.hardware_id` and the model supplies `imu.baudrate`.
Use the full Linux USB selector, for example
`USB VID:PID=0483:5740 SNR=399037573137`. VID and PID are four lowercase hex
digits each, and the serial is nonempty printable ASCII without spaces. The
driver opens a serial port only when exactly one enumerated port has that
complete ID. No match or multiple matches prevent IMU startup; an IMU required
by the run must be available before tracking. A Real run that selects the local
policy must set `runtime.imu_required: true`: the projected-gravity and
base-angular-velocity observations use the IMU.
The local ONNX policy must also declare the checkpoint and training
environment configuration file names and SHA-256 values, the training
repository and a full Git commit. For a Real run the SDK verifies the claimed
artifacts before it creates a DDS transport: the checkpoint and environment
files, plus the agent configuration when one is claimed, are looked up as
relative paths below the directory that holds the run file passed with
`--config` (for example the directory of `run.json`). Each must be a non-empty
regular file - no symbolic link, FIFO or path escaping that directory - and its
streamed SHA-256 must match the declared digest. A missing, unreadable or
mismatching artifact refuses startup. The training repository and commit remain
operator claims: the SDK starts no Git process and fetches nothing from the
training network, so this verification does not replace a signed policy
acceptance record. A run directory may, for example, hold `run.json`,
`model_2999.pt`, `params/env.yaml` and `params/agent.yaml`; the contract's
`*_file` values name the last three relative to that directory. The lookup
uses Linux `openat2` with `RESOLVE_BENEATH | RESOLVE_NO_SYMLINKS`, so this
Real-local gate requires Linux 5.6 or newer (CI uses Ubuntu 24.04); a kernel
without that lookup refuses startup instead of falling back to a path that
could follow a symbolic link.

The Real model defines each bus's vendor type, bit rates, ISO mode and
termination. If the adapter rejects any of these settings, the runtime stops
startup before enabling any motor. Verify the actual settings on the target
adapter; host acceptance is not a readback.

The model's `actuators` object defines each motor's `bus`, `motor_id`,
`direction`, effective `reduction_ratio`, `torque_constant`,
and optional `motor_model`. For a parallel ankle use the AB actuator names,
even in a PR run. The run's `ankle_feedback_skew_us` maps each ankle pair to the
maximum receive-stamp difference accepted for a pair; it is not geometry or
an encoder calibration.

A Sim instance specifies `backend: "sim"` and `simulation: "simulation.json"`
instead of hardware fields. The referenced file owns the XML path and digest,
joint/actuator mapping, body/site/weld names, simulator identity and timing,
initial scene pose, and optional preparation physics. `model_path` resolves
against `simulation.json`. Initialization targets and gains remain in `run.json`.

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

Opening a device is not enabling it. `RuntimeIo::Open` opens channels and
starts reception only. A Real run requires an operator's `--arm-real`; without
it the runtime refuses startup before opening devices. Deploy the runtime and
application together in the [private DDS namespace](../packaging/README.md#real-motion).
On an authorized start, runtime services and signal handlers are set up before
device initialization.
The backend submits zero torque before enabling individual motors, then submits
zero again. On a partial startup failure it attempts zero torque and per-motor
disable under the device lease. These are host send results, not proof of
drive state. `heartbeat-decode` never sends a frame; see the separate
[isolated single-actuator bench workflow](maintenance.md) for writes.

The vendor send is synchronous. Its worst-case wait is not documented by the
vendor, so the control-period claim is a bench qualification item, not an
assumption of the host code.

The runtime and `irmv_maintenance` take an exclusive `flock` before opening a
device. The lock identity is the physical device `(device_type, device_index)`
and the IMU hardware id, not the configuration bus name. The default directory
is `/run/lock/irmv`. An `IRMV_LOCK_DIR` override must be an absolute path
without symbolic links or `.`/`..` components. Use the same directory on the
same filesystem mount for runtime and maintenance. The directory must be owned
by the effective user and must not be group- or world-writable. Ancestors must
be owned by the effective user or root; writable ancestors must be sticky, as
on a typical `/run/lock`. Unsafe existing paths are refused, not repaired.
Locks are opened relative to the checked directory; each must be a regular
file owned by the effective user, with one hard link and no group/other write
bit. Provision the owner-only directory:

```
sudo install -d -m 0700 -o irmv -g irmv /run/lock/irmv
```

The installed `tmpfiles.d/irmv.conf` does the same. The lock is advisory: it
excludes SDK processes that honour it, not an unrelated program that opens the
vendor device directly. Stop legacy tools before starting the runtime.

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
