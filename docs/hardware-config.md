# Hardware configuration

Start with `run.json`, which references `instance.json` through `robot_instance`.
The instance references `model.json` through `robot_model`. A Real launch
validates the physical bindings and calibration and requires `--arm-real`.
For simulation pass `--config run.json --simulation simulation.json`. The
loader follows only `robot_model` in the instance. Files selected on the
command line resolve from the working directory. References inside files
resolve from the declaring file's directory.

| File | Owns |
| --- | --- |
| `run.json` | Active coordinates, running limits, gains, policy, I/O, telemetry and DDS. |
| `instance.json` | The model link, per-unit calibration and device bindings. |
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
accepted. Use `schema_version` 1. To migrate an existing installation, remove
`backend` and `simulation` from the instance and keep the hardware values.
For Fake tests put `"backend": "fake"` in the run. The loader still reads
legacy instances for existing deployments and recorded bundles. The SDK
launcher requires an explicit simulation profile for Sim.

## Model

The numbers in this illustrative example are not calibrated values.

```json
{
  "schema_version": 1,
  "model_id": "irmv-v3",
  "revision": "2026-11-candidate-1",
  "units": {"position": "rad", "velocity": "rad_s", "torque": "Nm"},
  "joints": [
    {"name": "left_ankle_pitch", "position_min": -0.8, "position_max": 0.8,
     "velocity_limit": 8.0, "torque_limit": 60.0},
    {"name": "left_ankle_roll", "position_min": -0.4, "position_max": 0.4,
     "velocity_limit": 8.0, "torque_limit": 60.0}
  ],
  "buses": [
    {"name": "can0", "device_type": 41, "arbitration_bps": 1000000,
     "data_bps": 5000000, "iso_mode": true, "resistance_enabled": true}
  ],
  "motor_profiles": {
    "ankle": {
      "torque_constant": 0.4902, "current_sense_gain": 20,
      "torque_slew_rate_nm_s": 100
    }
  },
  "actuators": {
    "left_ankle_motor_a": {
      "bus": "can0", "motor_id": 1, "direction": 1,
      "reduction_ratio": 1.0, "motor_profile": "ankle",
      "position_min": -2.0, "position_max": 2.0,
      "velocity_limit": 12.0, "torque_limit": 40.0
    },
    "left_ankle_motor_b": {
      "bus": "can0", "motor_id": 2, "direction": -1,
      "reduction_ratio": 1.0, "motor_profile": "ankle",
      "position_min": -2.0, "position_max": 2.0,
      "velocity_limit": 12.0, "torque_limit": 40.0
    }
  },
  "parallel_bindings": [
    {
      "name": "left_ankle",
      "actuators": ["left_ankle_motor_a", "left_ankle_motor_b"],
      "logical_joints": ["left_ankle_pitch", "left_ankle_roll"],
      "mechanism": "two_rod_ankle",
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

- `joints` may contain up to 64 entries and declares **logical joints only**.
  Names are unique, `position_min < position_max`, and `velocity_limit` /
  `torque_limit` are positive physical requirements.
- `actuators` declares **motors only**. An independent one-to-one joint uses
  its `actuator` field to name a differently named motor, or omits it when
  the motor has the same name. A parallel joint omits `actuator`; its motors
  are named in `parallel_bindings`.
  A bound motor additionally carries all four of `position_min`,
  `position_max`, `velocity_limit` and `torque_limit`; an ordinary actuator
  omits them. Within a parallel binding, motor and logical names are distinct.
- `parallel_bindings` is optional and may contain up to 32 bindings. Each
  binding declares two distinct motor names and two distinct logical joint
  names in its own side order, plus `mechanism: "two_rod_ankle"`. A motor or a
  logical joint belongs to at most one binding.
- Geometry is in metres in the model's neutral ankle frame: `pivot`,
  `crank_cos`, `crank_sin` and `foot_attachment` are three-number vectors,
  `length` is positive, `branch` is exactly `-1` or `1`, `roll_origin` is the
  offset from the pitch pivot to the roll pivot, and `seed` is the working-region
  logical-joint seed.
- The calibrated motor interval of a binding must lie inside `(-π, π)`.
  The solver uses one motor revolution; a wrapped multi-turn calibration must
  be rebased before deployment.

Geometry belongs to the model, not to the deployment: changing the mechanism
requires a new model revision, not tuning the robot file. The loader never falls
back to default geometry.

## Control coordinates: direct motor and logical joint

- **`direct_motor`** exposes the calibrated output shaft of each bound motor:
  the two names in a binding's `actuators`. Motor commands are not transformed
  through the mechanism; only the shared physical torque cap applies.
- **`logical_joint`** exposes the binding's `logical_joints`, in that order.
  Logical feedback is the closed-chain solution of the two motor positions,
  logical velocity comes from `J * dq_logical = dq_motor`, and logical
  estimated torque is `Jᵀ * tau_motor`. A nonzero logical command is solved as
  `Jᵀ * tau_motor = tau_logical` on the same valid read.
- An independent one-to-one joint is unaffected and keeps its own coordinate.

A deployment selects one coordinate per binding with a top-level map whose size
must equal the model's binding count:

```json
"parallel_control_space": {"left_ankle": "logical_joint"}
```

Every binding must have an entry when the model declares bindings; a binding
without an entry is an error, never an implicit default. The map is omitted or
empty only when the model has no bindings. Fake instances must use a model
without `parallel_bindings`. Simulation shares the model's bindings and motor
records without the instance's Real device or encoder-offset calibration; its
prepared engine and initial stance remain natively logical. See
[simulation](simulation.md) for the declared native channels.

The active runtime layout follows the model's logical joint order: each
binding's two logical positions in that order are replaced by the names of the
selected coordinate, in the binding's own side order; all unpaired joints stay
in place. The runtime DOF count always equals the logical joint count, and no
active name may repeat. The motor names remain the physical addresses used by
the instance, the driver and maintenance, whichever coordinate is active.

If one deployment provisions several selections, `parallel_control_profiles`
may replace the joint-keyed sections for a non-default selection:

```json
"parallel_control_profiles": [
  {
    "selection": {"left_ankle": "direct_motor"},
    "overrides": {
      "joint_position_limits": {"left_ankle_motor_a": {"min": -1.5, "max": 1.5}},
      "runtime": {"damping": {"kd": {"left_ankle_motor_a": 0.5,
                                     "left_ankle_motor_b": 0.5}}},
      "application": {"policy": {"model_path": "motor_policy.onnx",
                                 "inference_timeout_us": 100000}}
    }
  }
]
```

The run's `parallel_control_space` must match one profile's `selection`
exactly unless every binding is `logical_joint`, in which case the base
document is used and no profile is consulted. A profile replaces the named
map or section wholesale — no per-axis merge with the base. The only allowed
targets are `joint_position_limits`, `runtime.damping`, `runtime.safety`,
`runtime.continuity`, `application.initialization` and `application.policy`.
Paths resolve against `run.json`. Unused profiles are not part of the
configuration identity.

## Limits and safety

Each active logical joint resolves its bounds from the model first:

- `position_min` / `position_max` are physical requirements.
- `velocity_limit` / `torque_limit` are physical requirements.

The deployment may narrow, never widen them:

- Optional top-level `joint_position_limits` maps an active axis (logical joint
  or direct motor) to `{"min": ..., "max": ...}`. The loader requires
  `min < max` and containment inside that axis's model range, and rejects names
  that are not active.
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
- For a `logical_joint` binding, the logical joint bounds define the allowed
  workspace. The bound motors' position, velocity and torque limits come from
  their actuator records and are kept separately; neither coordinate
  substitutes for the other. A `direct_motor` active slot takes its runtime
  bounds from that motor record.

Paired safety behavior on Real:

- A pair is usable only from two motor samples that are both valid, connected,
  within limits, fresh and no more than `parallel_feedback_skew_us` apart.
  Feedback preserves both receive stamps so the runtime can check pair age and
  causality, uses the lower frequency, and keeps the underlying hardware fault
  metadata.
- A missing, stale, over-skew, out-of-workspace, singular or failed-solve
  pair produces no valid logical feedback. A motor reading is never presented
  as a logical joint, and a failed Jacobian is never reused.
- Nonzero output requires the current read's valid pair. If either motor
  torque limit would be exceeded, the requested pair is scaled together,
  preserving direction. If a nonzero logical command cannot be transformed, the
  whole bus write is refused before any frame is submitted; the runtime's
  existing write-failure and zero-torque fallback then applies. A safety zero
  is delivered even for an invalid pair. A tracking ramp toward zero still
  requires fresh pair feedback while either motor command remains nonzero.
- `direct_motor` output also checks the mechanism workspace, but never
  transforms the command through the logical coordinates.

The backend separately exposes both sides of every binding for observation.
Motor fields come from the calibrated current read; logical fields are only
present when the same read produced a usable pair. A valid first motor stays
observable when its partner is missing or late. Real-only raw rotor angle,
speed and current are captured before calibration and are never fabricated.

## Instance

A Fake instance needs no calibration:

```json
{"schema_version": 1, "robot_model": "model.json"}
```

A Real instance records the CAN device/channel for each model bus and the
measured encoder zero for each physical actuator. Its `buses` object is keyed
by model bus name and each binding supplies `device_index` and `channel`.
Its `actuators` object is keyed by motor name and each entry supplies
`encoder_offset` in **rotor-side radians**; every motor in the active layout
needs one, including a bound motor whose logical side is selected. If an IMU is
configured, the instance
supplies `imu.hardware_id` and the model supplies `imu.baudrate`.
Use the full Linux USB selector, for example
`USB VID:PID=0483:5740 SNR=399037573137`. VID and PID are four lowercase hex
digits each, and the serial is nonempty printable ASCII without spaces. The
driver opens a serial port only when exactly one enumerated port has that
complete ID. No match or multiple matches prevent IMU startup; an IMU required
by the run must be available before tracking. A Real run that selects the local
policy must set `runtime.imu_required: true`: the projected-gravity and
base-angular-velocity observations use the IMU.

`External` is not a local policy source and is not selected with
`--locomotion-source`: every run opens the independent external target feed, and
the operator enters the mode from `Ready` with the external key. A Real
deployment that intends to use it must run the approved producer on the same
DDS domain and interface (see
[network isolation and trust boundary](../packaging/README.md#network-isolation-and-trust-boundary)).
The producer reads `RobotState` read-only and publishes unarmed targets; the
runtime's position, velocity, torque, continuity, source-state and watchdog
rules still apply to every adopted target.

The local ONNX policy must carry the `irmv.deployment` contract. The SDK
validates the embedded contract at startup. Its `source` fields record
training provenance; the checkpoint and training configuration files do not
need to be installed on the robot.

The Real model defines each bus's vendor type, bit rates, ISO mode and
termination. If the adapter rejects any of these settings, the runtime stops
startup before enabling any motor. Verify the actual settings on the target
adapter; host acceptance is not a readback.

The model's `actuators` object defines each motor's `bus`, `motor_id`,
`direction` and effective `reduction_ratio`. It can reference a `motor_profile`
or provide motor parameters inline. The optional `motor_model` label is
metadata only. A bound motor also carries its four limits. The run's
`parallel_feedback_skew_us` maps each binding to the maximum receive-stamp
difference accepted for a pair.
It is required for a Real run that declares bindings; a Sim run may carry it,
and the loader ignores it. Fake rejects it.

The Real bus, motor, calibration and IMU fields are declared in the shared
model and instance documents. Simulation uses only the model link from the
instance and the applicable model facts, including motor limits for parallel
bindings. The separately selected simulation file owns the XML path and digest,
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

### Motor profiles and tracking torque on Real

Each entry in `motor_profiles` requires a positive `torque_constant` and may
set `current_sense_gain` and `torque_slew_rate_nm_s`. Explicit values on an
actuator override those in its profile. Inline models remain supported.
Omitting the rate leaves that motor without an
individual slew limit. A supplied rate must be finite and positive.

The shipped profiles use these provisional settings for offline evaluation.
Verify torque response and closed-loop stability on a supported bench before
motion. A lower rate can delay corrective torque during balance control.

| Profile | Tracking rate | Maximum change per 2 ms tick |
| --- | ---: | ---: |
| 8520 | 200 N·m/s | 0.4 N·m |
| 6020 | 100 N·m/s | 0.2 N·m |

The Real backend limits tracking torque after ankle mapping and actuator
caps. Each step starts from the last accepted motor command, including
across producer changes. The interval is the smaller of elapsed time and
one nominal control period. The first step starts at the arming zero.
Both ankle motors move by the same fraction of their requested changes,
using the tighter constraint. Damping, stops and fault fallbacks take
effect immediately. Rejected writes never advance the ramp.

The command gate still validates incoming targets independently. Recorded
`output_torque` is the runtime request before motor mapping and slew limiting.
The limit applies to the motor command before current encoding. It does
not bound supply power or guarantee physical torque. Fake and Sim keep
their existing output behavior.

### Current sensing on Real

Set `current_sense_gain` per physical actuator to match the DRV8353 gain in
V/V. Both supported settings assume a 2 mΩ shunt and a 3.3 V ADC reference.
Omitting the field preserves the legacy 20 V/V conversion. The shipped
lower-body and fixed-neck models use 20 V/V for both motor families.
Hips and knees use the 8520 profile at 2.2 N·m/A. All other motors,
including the fixed-neck waist, use the 6020 profile at 0.4902 N·m/A.

The pinned RuntimeIo codec assumes 20 V/V. The adapter passes it
`torque_constant * 20 / current_sense_gain` for encoding and multiplies
decoded current by `20 / current_sense_gain` before recording or computing
torque. Keep the model's `torque_constant` in N·m per physical ampere.
The signed 16-bit current command spans approximately ±41.25 A at 20 V/V
and ±20.625 A at 40 V/V. The codec saturates outside that range.

Changing 20 to 40 doubles the command counts for the same torque up to
saturation. Verify the installed gain, shunt and physical torque calibration
before enabling motion, especially if a previous calibration used SDK-reported
current. Historical recordings retain their original scaling.

## Device ownership

Opening a device is not enabling it. `RuntimeIo::Open` opens channels and
starts reception only. A Real run requires an operator's `--arm-real`; without
it the runtime refuses startup before opening devices. Deploy the runtime and
application together in the [private DDS namespace](../packaging/README.md#real-motion).
On an authorized start, runtime services and signal handlers are set up before
device initialization. While waiting for initial feedback, the launcher
reports fresh motor counts per bus and lists missing physical CAN addresses
and actuator names. `NO FEEDBACK` means no configured motor on that bus has
fresh feedback. It cannot establish whether the bus is physically empty.
No motor commands are submitted during this wait or after a first-frame
timeout. An operator Reset after recovery repeats the Boot checks.

Once the pre-activation healthy window passes, the backend submits zero torque before enabling individual motors, then submits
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
