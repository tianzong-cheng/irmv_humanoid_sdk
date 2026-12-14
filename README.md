# IRMV humanoid SDK — execution runtime and supervising application

The humanoid runtime: the standalone execution runtime (`robot_runtime`), the
supervising upper process (`application`) that drives it, the frozen protocol
they speak over real DDS, and the deterministic and real-DDS suites that prove
both. The default build is the **Fake** deployment. An opt-in real build adds
the CAN-FD/IMU backend and the maintenance program; it has no hardware evidence
yet and makes no physical-execution claim.

## Build

Requirements: a C++17 compiler, CMake ≥ 3.22, Python 3 (test harness and
tools; `numpy` and `onnx` are needed when the application is built, the
default, because the build generates the policy model fixtures), and network
access on the first configure — the pinned matched CycloneDDS 11.0.1 pair (C
runtime and C++ binding) and the pinned nlohmann/json are fetched and built
from their pinned commits. CMake also fetches SHA-256-pinned pugixml 1.15
for URDF parsing (or set `FETCHCONTENT_SOURCE_DIR_PUGIXML` to an extracted
1.15 release). ONNX Runtime 1.22.0 is downloaded and SHA-256
verified when the application is configured, unless a prebuilt prefix is
given. The real-backend submodule requires CMake ≥ 3.26. The robot description (URDF
and meshes) is the pinned `deps/irmv-humanoid-v3-description` submodule;
`git submodule update --init deps/irmv-humanoid-v3-description` fetches it for
the Bench view, Sim, and installation. A Fake-only build works without it, but
the install then omits the robot description.

```bash
git submodule update --init deps/irmv-humanoid-v3-description
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

A prebuilt CycloneDDS prefix (built by the two-stage recipe in
`cmake/Dependencies.cmake`) shortens configuration:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug \
      -DIRMV_CYCLONEDDS_PREFIX=/path/to/cyclonedds-prefix
```

`robot_runtime` and `application` are the two processes these phases ship.
`read_record` is always installed; the application build adds
`external_producer` and `verify_policy_sample`. `runtime_client`,
`confirmation_test` and the `*_test` binaries are test-only and are never
installed.

## Launch an installed SDK

Use `cmake --preset sim -DIRMV_SIMULATION_PYTHON=/path/to/sim-venv/bin/python`
for a workstation, or `cmake --preset robot` for a robot (with the pinned
hardware dependencies available). Build with `cmake --build --preset sim` or
`cmake --build --preset robot`, then install
with `cmake --install build/sim --prefix /path/to/sim-sdk` or
`cmake --install build/robot --prefix /path/to/robot-sdk`. Use a separate,
empty prefix for each package: CMake install does not remove files left by
another preset. These commands use the standard `bin`, `etc`, `lib` and
`share` layout.

### One-key install or update

The installer pulls the pinned Real submodules, verifies their commits and
vendor digests, builds, stages a version directory, preserves operator
configuration and switches the stable prefix symlink. Real host provisioning is
idempotent and never arms motion.

```bash
python3 tools/install_sdk.py real --config-dir /path/to/real-config
python3 tools/install_sdk.py sim  --config-dir /path/to/sim-config
python3 tools/install_sdk.py real --check-only --dry-run
python3 tools/install_sdk.py real --rollback
```

A first install needs `--config-dir` with `run.json`, `instance.json` and
`model.json` (plus `simulation.json` for Sim). An update reuses the existing
`etc/irmv`, keeps operator assets under `share/irmv` that the new package does
not own, and reuses the existing service account and USB ids. Pass
`--service-user`, `--device-group`, `--can-usb-id` or `--imu-usb-id` to
override them; `--adopt` is required when the prefix is a legacy directory
rather than a symlink. See [packaging](packaging/README.md#one-key-installer).

To install with `--config-dir config/irmv_lower`, first put the exported
locomotion policy at `models/walk_261012_3k.onnx` in the source checkout.
See [local policy models](models/README.md) for verification instructions.

Provision `etc/irmv/run.json` for `sim` or `robot`. It references a
robot instance, which references a robot model. To simulate the same run,
select a separate profile with `--simulation`. Sim reads only `robot_model`
from the instance.
Relative paths resolve against the file declaring each reference. The
development build defaults to the shipped Fake `etc/irmv/fake/run.json`.
The install also carries the pinned robot description at
`share/irmv/robot_description/`; an installed `etc/irmv/model.json` references
it as `../../share/irmv/robot_description/urdf/irmv_v3.urdf`.
See [simulation preparation](docs/simulation.md) or
[hardware configuration](docs/hardware-config.md).

```sh
sdk=/path/to/sim-sdk
"$sdk/bin/irmv-sdk" --config "$sdk/etc/irmv/run.json" \
  --simulation "$sdk/etc/irmv/simulation.json" --web --viewer
```

Both packages include Studio. Sim `--web` starts a local Studio. Real `--web`
only sends telemetry to the [separate host Studio service](packaging/README.md#live-studio).
The `robot` package excludes simulation tooling. Viewer flags and unavailable features
are rejected before starting the SDK. In simulation, `x` leaves the
application while Ctrl-C requests whole-experiment shutdown. The Real runtime
requires an explicit `--arm-real`, also accepted by
the installed launcher. It permits drive writes; it is not hardware approval.
For PEAK hardware, [assign the dedicated CAN channels](packaging/README.md#dedicated-socketcan-interfaces)
after installation and after USB re-enumeration. DDS stays on loopback.
Use the [isolated Real deployment](packaging/README.md#real-motion) with a
bench-approved configuration and complete the
[physical release gates](docs/bench-acceptance.md#before-permitting-real-writes).
The installed launcher also forwards `--locomotion-source
none|local` to the application and `--stop-all` to the selected launcher.
`external` is not a startup source: the External mode is requested at runtime
with its keyboard action. `sdk_launch.py` leaves a surviving runtime running by
default; `--stop-all` sends it `SIGTERM` after the application exits. The
simulation launcher keeps the engine and runtime running (runtime-only) when the
application exits cleanly; with `--stop-all` it instead closes that session
through the coordinator's ordered shutdown. Simulation accepts
`--locomotion-source none`; with no local policy it runs sourceless and an
external producer can still be selected with the external key. For live Studio,
enable `telemetry.recorder.enabled` in the deployment config.
Open the URL printed by Studio itself, not by the Real SDK launcher.
For the read-only [Bench pose view](docs/experiment-web.md), declare the robot
description once in the model layer: `urdf_path` (relative to `model.json`) and
`imu_link`. Studio and the Bench view read that pair; no launch flag selects
them. In both Real and Sim, `b` (configurable) enters Bench from `ZeroTorque`
and locks out control until runtime restart. Real requests physical drive
disable; reported standby is not confirmation of power isolation.

## Run the default Fake deployment

The shipped configuration describes a two-joint fake robot at 500 Hz, DDS
domain 1 on interface `lo`, and logging into the relative `logs/` directory of
the process working directory:

```bash
build/robot_runtime --config config/fake/run.json
```

```text
usage: robot_runtime --config PATH [--simulation PATH] [--domain N] [--fake-scenario PATH] [--output-trace PATH]
```

* `--config PATH` is mandatory. The file is validated by the loader's own
  checks - `config/schema/run.json` documents them and a contract test keeps the
  two in step, but the schema file itself is not consulted at runtime. In the
  default build `backend` must be `fake`, and a configuration that selects
  `real` is refused before any device, DDS or log directory is touched.
* `--domain N` overrides `dds.domain` for this run (0..230). The override is
  applied by the configuration layer, so the published `config_id` describes
  the configuration actually in effect, domain included.
* `--fake-scenario PATH` injects scripted feedback and write acceptance into
  the fake backend (`tests/support/fake_scenario.json` is a documented
  example). It never adds a protocol topic and is refused for a non-fake
  backend.
* `--output-trace PATH` writes one JSON line per torque write attempt, so a tick
  whose write was refused appears twice: the refused attempt and the effective
  zero-torque fallback. It is a test-only option of the fake deployment; without
  it nothing is written.

Startup is ordered and fails loudly: parse the command line, load and validate
the configuration, build the runtime identity, initialise the fake backend,
construct the state machine and the logger, start the logger, then start the
transport. Every failure before the control loop reports on stderr and exits
non-zero (exit 1 for configuration, scenario and startup errors, exit 2 for a
usage error). A failure at the transport stage can already have created DDS
entities of this process; no command is sent.

The runtime reports its state on stderr through the structured logger
(`[runtime] runtime started`, `BootCompleted`, `status`, `shutdown`, …); the
same records are written into `logs/run_<utcstamp>/humanoid.log`.

Each new fault appears in the runtime diagnostics and on the launcher terminal,
including faults before startup completes. For a motor fault, look for the
joint or binding, motor name, CAN bus and decimal motor ID. Position limits
and observations use radians. For example, a waist yaw fault can read
`JointPositionExceeded joint=waist_yaw_joint motor=waist_yaw_motor bus=can4 motor_id=13 observed=-0.35703402838 limit=-0.349065850399`.
A coupled logical joint can implicate both motors. A fault without a motor
source, such as an IMU error, has no motor address.

### It is one process among independent processes

`robot_runtime` owns the control loop, the safety gates and the DDS endpoints.
A supervisor is a **separate process** that speaks the frozen protocol on the
frozen topics — it acquires a session, sends heartbeats and target commands,
and reads results and robot state. Nothing in the runtime calls into a client
and no client shares state with it: the phase ties them together only through
DDS, which is why the integration tests run the real binary against a real
client process. There is no in-process client library in this phase; the test
client (`tests/integration/runtime_client.cpp`) is a test artifact, not a
deliverable API.

### Leaving a behaviour is not shutting the process down

Two different things, deliberately kept apart:

* A **behaviour** is left when a deadline or an operator request takes the
  machine out of the state it was in: a command timeout falls back from
  `Tracking` to `Damping` and keeps the session; a supervisor timeout revokes
  the session and can leave `Damping` active; a fault latches.
  The runtime keeps running in every one of those cases.
* A **shutdown** is the process ending. `SIGINT`/`SIGTERM` asks for it, and the
  runtime exits with code 0 only once it is in `ZeroTorque` *and* the torque
  write of the tick was accepted. From `Boot`, `Tracking` or damping without a
  session it requests the protocol stop it can request, reports why it is still
  running, and keeps controlling until the confirmation arrives; under a
  latched fault it refuses to leave at all (a Reset is required, an exit
  request never clears a fault and never reports a clean stop). A forced process
  termination is not a clean shutdown or evidence of stopped actuators.

### Backends

The shipped demo selects `backend: fake` in its run. A Real run requires
the [hardware model and instance](docs/hardware-config.md),
a build with `-DIRMV_ENABLE_REAL_BACKEND=ON`, and `--arm-real` at startup.
The 12-axis data in [`config/irmv_lower/`](config/irmv_lower/) is for review,
not a deployable Real configuration.

```bash
cmake -S . -B build-real -DCMAKE_BUILD_TYPE=Debug \
  -DIRMV_ENABLE_REAL_BACKEND=ON \
  -DIRMV_IRMV_CONTROL_SOURCE_DIR=$PWD/deps/irmv_control \
  -DIRMV_YIS_IMU_SOURCE_DIR=$PWD/deps/yis_imu_driver
cmake --build build-real -j2
```

The Real build links the pinned drivers and takes an exclusive device lock
before opening. Opening sends no frame; arming can enable motors and submit
torque frames. The vendor send is synchronous and its worst-case wait must be
measured on the bench before claiming a control-period bound. `Applied` means
the host accepted the submission, not that a motor applied it. See the
[firmware and hardware evidence gaps](docs/hardware-migration.md#missing-facts-and-gates)
and the [bench acceptance record](docs/bench-acceptance.md).

A runtime-only build (`-DIRMV_BUILD_APPLICATION=OFF`) builds `robot_runtime`
without ONNX Runtime or the upper process. The maintenance program is built with
`-DIRMV_BUILD_MAINTENANCE=ON` (requires the real backend); writes are restricted
to an [isolated single-actuator bench](docs/maintenance.md). `tools/sdk_launch.py`
normally starts the application after the runtime reports readiness.
On Real, an authorized start waits in receive-only Boot for stable motor
communication. **Activation can happen automatically even after a long wait.**
Keep the robot supervised. Press Ctrl+C to cancel a pending start and verify
shutdown before leaving the robot. Disconnecting the terminal is not a stop.

Missing, disconnected, stale, slow or unsynchronized motor feedback restarts
the configured healthy window. There is no overall motor wait deadline.
The fixed-neck configuration requires at least 400 Hz for 100 consecutive ms
with fresh, valid feedback. After activation, full feedback checks apply
immediately. A second healthy window under zero torque precedes Standby.

**If the Real runtime latches Fault during startup, the application starts
in Fault.** The terminal shows the cause and any affected motor. Position
or velocity violations, driver errors and required IMU faults all follow
this path. A fault before activation keeps the runtime receive-only with
`NoDriveOutput`. A fault after activation retains the zero-torque fallback.

Correct the cause and wait for healthy feedback before pressing Reset
(default `r`). Reset of a receive-only fault restarts Boot and can lead
to automatic activation once the checks pass. Feedback recovery alone
never clears the latch. Device-open and activation failures still abort
startup because the runtime shuts down.

The launcher relays periodic feedback reports while waiting. If the runtime
stops reporting progress during armed startup, the launcher requests shutdown
after the readiness timeout (default 20 s). With recording enabled, the host
Studio service can show the partial pose in **Bench maintenance** when a fresh
IMU and at least one valid joint are available.

After the application exits, the launcher leaves the runtime running unless
`--stop-all` was given. `--stop-all` sends `SIGTERM`; it is not an independent
safety path or a guarantee of a physical stop.

## Run the application: the supervising upper process

`application` is the upper layer of the two-process fake deployment. It never
starts, stops, signals or holds the process id of the runtime: it enters through
DDS alone, and the lower layer keeps running - and keeps damping - after the
upper one is gone. Start the runtime first, then the application, on the same
domain and with the same configuration file:

```bash
build/robot_runtime --config config/fake/run.json --domain 3
build/application  --config config/fake/run.json --domain 3
```

```text
usage: application --config PATH [--simulation PATH] [--domain N] [--locomotion-source local|none]
```

`--config` is mandatory and `--domain N` (0..230) overrides `dds.domain` exactly
like the runtime's option, so both processes describe the same configuration
digest and the same instance. The file carries the runtime section plus the
`application` and `input` sections of the upper layer.

### Keys

| Key | Action |
| --- | --- |
| `space` | emergency stop: latch `OperatorEmergencyStop`, enter `Fault`, request `Damping`. The latch is left only by an explicit Reset |
| `d` | damping stop: `Standby`/`Initializing`/`Ready`/`Locomotion`/`External` → `Damping` |
| `i` | initialize: `Damping` → `Initializing` (a trajectory towards `application.initialization.target_position`), then `Ready` once the target is reached and stable |
| `l` | locomotion: from `Ready`, arm the local policy this run was started with and let the first frame it produces become the first frame of the Tracking request; the confirmed context enters `Locomotion`. Inert for a sourceless run and refused from any other behaviour |
| `g` | external: from `Ready`, select the one eligible external target producer visible at that press and ask the runtime to enter the external mode. Zero or more than one eligible source refuses this attempt without a fault; the key is inert from any other behaviour. Configurable as `start_external` |
| `z` | zero torque: request a zero-torque stop; a confirmed `ZeroTorque` brings a non-faulted behaviour back to `Standby` |
| `b` | Real or Sim Bench: from `ZeroTorque`, disable drive output and latch out control until runtime restart |
| `r` | reset: the only way out of a latched `Fault`, and only into `Standby`, on a confirmed fresh `ZeroTorque` |
| `x` | exit (see below) |
| `w` / `s` | body-velocity intent forward / backward |
| `a` / `f` | body-velocity intent left / right |
| `q` / `e` | body-velocity intent yaw left / right |

The bindings live in `input.bindings`. In Real and Sim the `bench` action
defaults to `b` if omitted; other unbound bytes are inert. `emergency_stop`
must be the space character. `w`/`a`/`s`/`f`/`q`/`e` maintain and expire the
body-velocity intent (`input.intent_timeout_us`) that the local policy
tracks while in `Locomotion`; with no local source selected and no `l` pressed,
no intent ever becomes a joint target. An external producer reads
`RobotState` itself and receives no intent from this application.
`start_locomotion` may stay unbound, and is then inert like every other unbound
byte; `start_external` defaults to `g` when omitted.

### Status line

```text
[application] behavior=<X> runtime=<Y> output=<Z> session=<owned|lost|none> pending=<operation|-> reject=<reason|-> fresh=<yes|no> init=<ok|refused|-> cause=<fault cause|-> stop=<lower stop reason|-> external=<->|refused|pending|owned> context=<->|id=... epoch=... candidate_seq=...> fault=<runtime fault reasons|->
```

`behavior` is the upper behaviour (`Starting`, `Standby`, `Damping`,
`Initializing`, `Ready`, `Locomotion`, `External`, `Fault`, `Bench`;
`Locomotion` is entered only after the local policy supplies a first frame and
the runtime confirms the tracking context; `External` only after a selected
external source is admitted by the runtime), `runtime`/`output` the lower
layer's own `execution_state`/`output_action` (`Unknown` while no current state
is known), `pending` the operation of the request the application waits on,
`reject` the reason of the last refused request, `fresh` whether a `RobotState`
arrived inside `application.supervision.state_timeout_us`, and `init` reports the
initialization: `ok` while it runs or holds, `refused` for the iteration that
refused an un-runnable plan. `external` is `-` when no external attempt or
context exists, `refused` for a press that selected zero or multiple eligible
sources, `pending` while `ENTER_EXTERNAL` is on the wire, and `owned` once the
runtime confirmed the pinned source. `context` names that source's process
instance, epoch and adopted first sequence while pending or owned, and is `-`
otherwise.

`cause` is the application's own latched fault cause (`-` while it holds none,
otherwise `OperatorEmergencyStop`, `RuntimeFault`, `RuntimeUnreachable`,
`RuntimeRestarted`, `InitializationFailed`, `RequestTimeout` or
`UnexpectedContext`), and `stop` is the lower layer's own reason for the last
stop it made, as its current state reports it (`-` when it reports none or is
not known, otherwise `Requested`, `CommandTimeout`, `SourceStateTimeout` or
`SupervisorTimeout`). `fault` shows the distinct latched reasons from fresh
runtime feedback, for example `cause=RuntimeFault fault=JointVelocityExceeded`.
An application-only fault still reports its own `cause` without inventing a
runtime failure. The interactive simulation launcher aligns the leading
`behavior`, `runtime`, `output` and `session` columns, drops the fields that do
not apply, and colors readiness, warnings and faults; `NO_COLOR` or a
non-terminal stream keeps the plain line. `application.log` is always plain.
The line is printed once initially, then only when the
displayed fields change. A single
request may produce multiple lines as those fields change; a repeated request
that leaves them unchanged produces none. Idle operation does not repeat the
line.

### Exit

`x`, `Ctrl+C` and `SIGTERM` are the same exit: the signal handler writes one
atomic flag, and the loop turns it into exactly the ordered exit the key raises.
Target generation stops, the pending request is cancelled, the runtime is asked
for `Damping`, and the application waits for the `Result` **and** a fresh
`RobotState` that shows the stop, or for
`application.supervision.request_deadline_us`, whichever comes first:

```text
application: loop iterations=N overruns=M worst_gap_us=X worst_rx_us=R worst_tx_us=T period_us=P
application: link results_dropped=A states_dropped=B requests_dropped=C commands_dropped=D heartbeats_dropped=E inbound_rejected=F read_failures=G
application: exit stop=confirmed state=Damping   # the stop was proven, exit 0
application: exit no-drive=confirmed state=Bench  # runtime is latched, exit 0
application: exit stop=unknown lower=Fault       # the runtime was already in Fault, exit 3
application: exit stop=unknown lower=Unknown     # the stop was never proven, exit 3
```

The first line is the loop's own pacing, printed before the exit line the way
the runtime prints `overruns` and its worst overrun in the clean-shutdown line:
an iteration counts as an overrun when it started more than two loop periods
after the one before it - it skipped a whole turn - and the worst gap is what a
supervision stall looks like from this side. The one after it splits that stall
into the two halves of the transport: the worst time the thread spent draining
the inbound lanes (`worst_rx_us`) and the worst time it spent in the sends the
behaviour asked for (`worst_tx_us`). A gap far larger than both of them is a
stall of the thread itself, not of the link, and the line after it is the link's
own evidence: the samples a lane refused, the samples that failed validation, and
the reads that ended a loop. A silence on the wire with a healthy gap and empty
link counters is neither process stalling - it is a lane that lost samples
between two processes that were both on time.

Exit codes: `0` a confirmed stop, `1` a configuration or startup error (the
hardware was never commanded - a startup that failed at the transport can
already have created DDS entities of this process, it just never sent a
command), `2` a usage error, `3` the bounded exit that could not prove a stop.
A `3` never says `damped`, `stopped` or `safe`: the runtime keeps its own
output rule - the damping it was already commanding, or the fault output it
latched - and this process exits without touching it. The terminal attributes are
restored on every exit path this process can observe, the signal path included.
Exiting the application is **not** shutting the system down; stopping the runtime
and releasing the device is a separate, explicit operation.

### `ZeroTorque` is not a power cut

`ZeroTorque` requests zero output torque: it is not power-off, a brake or
proof of physical stop. The demo `space` binding latches a **software** stop
and requests `Damping` when the lower state permits it. A lower fault keeps
its own output rule, which can still command damping. The software stop needs
the host and DDS link; a lost host or a blocked control loop cannot run the
runtime watchdogs. Real deployment requires an independent hardware emergency
stop, verified drive command-loss behaviour and a plan to support the robot
when torque is removed. Host `Applied` is not motor acknowledgement.

### The initialization bound the operator has to respect

`application.initialization.trajectory.duration_us` fixes the largest move the
initialization can admit: its first frame must satisfy the runtime's continuity
bounds and no frame may exceed the runtime's target velocity limits, so a start
position too far from `application.initialization.target_position` for that
duration is **refused** - the application prints `init=refused`, stays in
`Damping` and sends nothing - rather than attempted. Raising `duration_us` (and
`deadline_us` with it) admits a larger move. The shipped values are
demonstration values for the fake deployment and are **not bench-approved**.

### Optional elbow gravity compensation

For an upright, supported base, add this member under
`application.initialization` in the active run profile. The numbers illustrate
the format and have no hardware acceptance evidence.

```json
{
  "elbow_gravity_compensation": {
    "left_elbow_joint": { "scale": 0.5, "max_torque_nm": 2.0 },
    "right_elbow_joint": { "scale": 0.5, "max_torque_nm": 2.0 }
  }
}
```

Omit either joint to leave it uncompensated. Omit the whole member to disable
the feature (the default). Each scale must be in (0, 1], where 1 requests the
full model estimate. Each positive absolute cap must fit both the runtime
`command_limits.tau_ff` and `torque_limits` for that elbow.

The application reads `urdf_path` relative to the declaring robot model at
startup. The URDF supplies joint axes, transforms, masses and centers of mass.
Gravity is 9.81 m/s² along the root's negative Z axis. There is no IMU tilt
correction. Verify the root orientation, joint signs, zero positions and any
attached loads against the model. Each link from the elbow through the hand
needs inertial data. Fixed joints and measured revolute or continuous joints
are supported on the arm path. Missing or incompatible data fails startup.
The application configuration ID includes the URDF digest when enabled.

Each initialization frame uses measured positions, including shoulder and
wrist angles, to compute the static holding torque. The application scales
and caps it, then multiplies it by the trajectory's raised-cosine progress.
The first frame has zero feed-forward. At the end of the ramp and in Ready,
the full configured compensation remains active. The normal PD terms, command
checks and total torque limits still apply. Policy and external commands
supply their own feed-forward after handoff. Check torque continuity at that
transition. This feature targets gravitational load and does not correct
periodic tracking disturbances.

### What these phases do not ship

The shipped configuration carries no trained policy and selects the Fake
backend (`application.policy.model_path` is null); the opt-in real backend has
no physical-execution evidence yet. A `Locomotion` behaviour therefore needs the
local model the configuration points at, while the separate `External`
behaviour takes over a selected external target producer at runtime. The run
recorder is shipped but disabled
in the shipped configuration. Nothing here is a validated machine limit - every
gain, tolerance and limit is a nominal training or demonstration value - and the
phase-4 bench acceptance is still owed. The upper layer never re-implements a
lower-layer safety rule: the runtime's limits, watchdogs, fault rules and
damping stay independent of whether the application runs at all.


## The policy model contract (phase 3)

A local locomotion policy is a `policy.onnx` that carries its deployment
parameters in one model-level metadata key, `irmv.deployment`, whose document is
frozen by `schema/onnx-deployment-v1.schema.json`. The model is the single
source of the trained values - the ordered action joints, the default pose, the
per-joint kp/kd, the action scale and resolved offset, both clip layers, the six
observation terms and the normalizer. The SDK's robot model owns the axis
layout and physical bounds; the instance owns wiring and calibration; the
deployment owns runtime limits, initialization gains and fallback damping.
The runtime reads no ONNX policy.

```bash
# Point the application at a model and the experimental overrides that match it.
#   "application": { "policy": { "model_path": "policy.onnx",
#                                "inference_timeout_us": 100000 } }
python3 tools/verify_policy.py before.onnx policy.onnx
```

The local source is chosen at startup and never hot swapped. With no
`--locomotion-source` the application follows its configuration: a configured
`model_path` selects the local model, and a configuration without one - the
shipped Fake deployment - runs with no local source at all, so pressing `l`
arms nothing and the behaviour keeps holding `Ready`. `--locomotion-source
local` demands a model path and fails at startup without one; `none` states the
no-local-source case explicitly. `external` is not a CLI source: every run opens
the independent external target feed, and the operator enters `External` from
`Ready` with the external key. No mode is a hot swap: changing the source is a
stop, an initialization and a new authorization, which is the next section.

A recorded run carries a second file beside the samples: on every confirmed
locomotion context the application appends one line (schema
`irmv.policy_session` v2) to
`<telemetry.recorder.directory>/app_run_<UTC>_<unique>/policy_sessions.jsonl`
with the identity the runtime granted the context (`runtime_id`, `session_id`,
`producer_process_id`, `epoch`) and what produced it - for a local model, its
digest, its path, its I/O names, the digest of the `irmv.deployment` document it
declared and one row per gain the operator overrode, with the model's value and
the value that was sent; for an external producer, the process the runtime gated
and the gains its first frame declared. The runtime's own `sessions.json` cannot
carry that: the runtime never reads a deployment contract and links no
inference, so it names the model `unknown` and the application's file is what a
reader joins it to.

`tools/verify_policy.py` is the gate between the training export and this
deployment: it checks the model with the ONNX checker, refuses a model whose
document does not conform to the schema or does not agree with the graph it is
embedded in, proves the graph and the weights did not move when the document was
written, and compares the outputs of the two files on a fixed input. The
training side writes that document from the instantiated environment; see
`docs/testing.md` for the contract the recorded run produced and for what is
still missing before a `Locomotion` behaviour drives real hardware. The Fake
deployment enters `Locomotion` when a local source is configured; no
physical-execution claim is made.

## Run an external target producer

An *external producer* is a process that reads `RobotState` and continuously
publishes unarmed target suggestions on the independent
`irmv/v1/external_target` topic. It never acquires a session, never needs an
epoch, never joins a lockstep phase and never publishes
`irmv/v1/joint_command`. The operator admits it by pressing the external key;
only then does the runtime adopt its targets, under the selected process
instance and a new epoch. The topic, packet and QoS are frozen in
`docs/runtime-protocol.md`.

```bash
# one shell: the runtime, as always
robot_runtime --config config/fake/run.json --domain 1
# a second shell: the application, sourceless or with its local policy
application --config config/fake/run.json --domain 1 --locomotion-source none
# a third shell: the example producer, installed next to the two processes
external_producer --config config/fake/run.json --domain 1 --rate 50
```

Then the documented path: `d` (Damping), `i` (Initialize) to `Ready`, and `g`.
The application reports `external=pending` while the entry request is on the
wire and `external=owned` with the producer identity, epoch and adopted first
sequence once the runtime confirms it; the producer's own log names the targets
it publishes. `d` ends the context.

The selection is made once, at the press. Zero eligible producers or more than
one refuse that attempt (`external=refused`), keep the `Ready` hold and latch
nothing; the operator presses again after the source population changes. A
producer that is not running yet is not a startup error, and a producer that
joins after adoption never joins that context. If the pinned producer stops
publishing, the runtime's command watchdog returns Tracking to Damping while
keeping the session; the application follows it and does not take over another
source. Recovery needs a new initialization to `Ready` and a new `g` press.

`examples/external_producer.cpp` is an example and a test peer, not a machine
program: the gains, amplitudes and tolerances it uses are demonstration values
of the Fake deployment and are not a validated machine limit. It is also the
peer of the external acceptance test, which drives the independent feed,
selection, adoption, fallback and re-entry through the real application, the
real runtime and this process over real DDS.

## Recorded runs

Recording is disabled in the shipped configuration; it writes megabytes per
minute and is an explicit choice. Enable it in the shared `telemetry.recorder`
section (the runtime and the application read the same one):

```json
"telemetry": {
  "recorder": {
    "enabled": true,
    "sample_hz": 100,
    "queue_capacity": 256,
    "directory": "logs/runs"
  }
}
```

`sample_hz` must divide `runtime.control_hz` for the runtime recorder; the
application's velocity recorder uses the same rate with its own schedule. Both
processes write independent directories under `directory` (a `null` directory
means the log directory):

* the runtime writes `run_<monotonic-microseconds>/` with `meta.json`,
  `index.json`, `chunk_<n>.bin`, `sessions.json` and `faults.jsonl`;
* the application writes `app_run_<UTC>_<unique>/` with `meta.json`,
  `velocity.jsonl`, `index.json` and `policy_sessions.jsonl`.

The runtime's chunks are **schema 4**; a run whose metadata, index or chunk
declares schema 3 or an unknown version is refused by name, never reinterpreted.
Each row is one coherent control tick: the published state, the command in
force, the feedback that tick used and the output it produced. Joint target and
measurement columns are in the configuration's joint order (`q`/`dq`/`tau_ff`,
`kp`/`kd`, `measured_q`/`measured_dq`, `measured_tau_est`, `output_torque`,
plus the per-joint `joint_valid` flag). IMU columns are
`imu_orientation_rpy` (roll, pitch, yaw; rad), `imu_angular_velocity` (rad/s),
`imu_linear_acceleration` (m/s²) and `imu_rx_stamp_us`. Three limits matter:

* the driver contract fixes neither the IMU axis frame/order nor whether the
  acceleration includes gravity; `meta.json` records those as `unknown` and the
  recorder never transforms a measurement;
* `measured_tau_est` is the feedback's torque *estimate*, not a torque-sensor
  reading and not the commanded torque;
* `joint_valid` is the raw per-joint flag; it does not replace `feedback_valid`
  or the freshness checks. `send_accepted` is the host send path's answer, never
  a device acknowledgement.

The two directories are **never joined by row index**. Both metadata files carry
`{linux_clock_monotonic, boot_id, available}`; association requires the same
clock and boot, and an application row with `identity_known: true` whose
`runtime_id`/`session_id` appears in the runtime run's `sessions.json`. Rows of
another boot, instance, session or unknown identity are excluded and counted.
There is no cross-host clock synchronisation and no interpolation of a missed
sample.

`faults.jsonl` is the complete occurrence history, separate from the wire:
`RobotState.faults` remains the **first latched fault** and does not change until
a matching Reset. The sidecar records the first appearance of each key
(`{condition, joint_index}`, plus `error_code` for driver and write failures), a
sustained condition only once, and a recurrence after it disappears as a new
line. Non-finite values are the explicit strings `"NaN"`, `"+Inf"` and `"-Inf"`.
The index's `faults` block carries generation/queue/write loss spans and a
`complete` marker; a killed run is incomplete (`complete: false`), and a
`faults.jsonl` line that was cut short is reported as truncation, not data.
There is no fsync or durability promise.

Both metadata files carry `sdk_git_sha`: the commit `HEAD` of the build's source
tree when that tree is the Git root, or `unknown` without Git/a commit. It
identifies the build's commit, **not** a clean or exact source tree - uncommitted
changes are not captured. The application's metadata states
`model.status = loaded | none | unloaded`; only `loaded` carries a model name,
path and SHA-256, and that SHA-256 is the application's own loaded model. An
External mode entered by key does not change the configured local source and
leaves the model block null rather than inventing a name; the adopted producer
is recorded in the application's policy-session sidecar.

Read and export a recorded run with the installed reader and the Python tool
(the exporter consumes `read_record`'s output; it is a source tool, not an
installed binary, and needs `numpy`):

```bash
# Runtime run: rows in [from_us, to_us) and the summary.
build/read_record --run logs/runs/run_<id> --summary-only
build/read_record --run logs/runs/run_<id> --from-us 1000000 --to-us 2000000

# Application run: velocity and policy-session rows.
build/read_record --run logs/runs/app_run_<UTC>_<unique> --summary-only

# NPZ of the runtime run, optionally associated with the application run.
python3 tools/record_to_npz.py logs/runs/run_<id> run.npz \
  --reader build/read_record
python3 tools/record_to_npz.py logs/runs/run_<id> run.npz \
  --reader build/read_record \
  --application-record logs/runs/app_run_<UTC>_<unique> \
  --from-us 1000000 --to-us 2000000
```

`--from-us` is inclusive and `--to-us` exclusive, both on the monotonic row
stamp. A window does not change association: the exporter associates and
computes hold-forward over the whole application run first, then selects the
rows to write. `velocity_*` arrays keep their own length;
`velocity_hold_forward/lateral/yaw` are attached to the runtime rows and are
`NaN` outside a contiguous recorded segment (before the first sample, past one
period after the last, across a gap or an indexed loss). `fault_*` arrays also
have their own length and use `-1` for a joint-less fault.
`association_ok`/`association_reason` state whether the application stream
joined; a refused association still writes the runtime archive.

A recorded run is evidence about this host, this boot and the code that wrote
it, not a device: the Fake backend has no physical-execution evidence. See
[`docs/runtime-protocol.md`](docs/runtime-protocol.md) for the complete schema,
association rules and fault-history contract, and
[`docs/testing.md`](docs/testing.md) for the tests that prove them.

## Install

```bash
cmake --install build --prefix /tmp/irmv-sdk-stage
```

The installed tree is self-contained and portable — it can be copied to another
machine and run from any working directory:

```text
<prefix>/bin/robot_runtime                      the runtime
<prefix>/bin/application                        the supervising upper layer
<prefix>/bin/external_producer                  the example producer
<prefix>/bin/read_record                        the recorded-run reader
<prefix>/bin/verify_policy_sample               the policy reference tool
<prefix>/bin/irmv_maintenance                   the bench tool, when built
<prefix>/etc/irmv/fake/run.json                      the default Fake deployment
<prefix>/etc/irmv/fake/{instance,model}.json
<prefix>/etc/irmv/schema/                       the configuration schemas
<prefix>/lib/libddscxx.so*, libddsc.so*         the DDS libraries, when they
                                                are not provided system-wide
<prefix>/lib/libonnxruntime.so*                 the inference runtime, when the
                                                application is built
<prefix>/lib/                                   the pinned vendor libraries,
                                                when the real backend is built
```

The installed binaries find their libraries through the relative rpath
`$ORIGIN/../lib`; no installed artifact carries a build or source path in its
dynamic section (a Debug build still embeds source paths in its DWARF debug
information, so ship a release build if the tree must be path-clean). The
installation bundles every shared library the processes resolve outside the
platform directories and fails if one cannot be resolved, and it verifies that
each installed binary that needs the bundle has exactly that one relative rpath
entry.

```bash
mkdir -p /tmp/run && cd /tmp/run
/tmp/irmv-sdk-stage/bin/robot_runtime \
    --config /tmp/irmv-sdk-stage/etc/irmv/fake/run.json --domain 227
# ... BootCompleted {from="Boot" to="ZeroTorque"} ...
# In a second shell, the same staged configuration and the same domain:
/tmp/irmv-sdk-stage/bin/application \
    --config /tmp/irmv-sdk-stage/etc/irmv/fake/run.json --domain 227
# [application] behavior=Standby runtime=ZeroTorque output=ZeroTorque ...
# Ctrl-C in *this* shell (the application's): the upper process exits through
# its ordered stop, and the runtime in the other shell is not touched:
# application: exit stop=confirmed state=Damping
# It is the runtime's own shell that stops the runtime:
# (there) Ctrl-C -> robot_runtime: clean shutdown: state=ZeroTorque ticks=... overruns=...
```

## Formatting and CI

Repository formatting is managed by pre-commit:

| Scope | Formatter |
| --- | --- |
| First-party C/C++ | clang-format 18.1.8 with the root `.clang-format` |
| First-party `.py` files | Ruff import sorting, default lint checks, and formatting |
| `web/` JavaScript, CSS and HTML (including tests) | Prettier (single quotes in JavaScript) |

Generated code and vendored dependencies are excluded. With Python 3.10+
and Node.js 20+ (`node` and `npm`) available:

```bash
python3 -m venv .tools/format
.tools/format/bin/pip install -r tools/requirements-format.txt
.tools/format/bin/pre-commit install --install-hooks
.tools/format/bin/pre-commit run --all-files
```

The commit hook formats staged files. If it rewrites anything, review and
stage the formatted files before retrying the commit. CI runs the same hooks
on all tracked files and fails if any formatter makes changes. Web formatting
does not add a build step or browser runtime dependencies.

For C/C++ only, the existing CMake targets remain available after configuring
the build:

```bash
cmake --build build --target format-check  # read-only; prints diffs
cmake --build build --target format        # formats in place
```

Both targets use `tools/format.py`, the same pinned formatter and the same
first-party source selection as the C/C++ hook. CI does not run a second
CMake format check.

## Documentation

* `docs/runtime-protocol.md` — the frozen topics, message fields, enums, QoS
  and the identity/session/epoch, timeout and fault semantics, plus the
  independent external target feed and the external entry/fallback rules.
* `docs/testing.md` — every deterministic and real-DDS test with what it
  proves, how to run the suites, the DDS domain policy, the phase-3 acceptance
  runs with their numbers, and what this phase does not cover.
* `docs/hardware-config.md` — the real-backend configuration, loader rules,
  unit conversion and device-lease semantics.
* `docs/hardware-migration.md` — provenance of the hardware facts and the
  candidate wiring; `docs/bench-acceptance.md` — the software evidence and the
  still-unrun bench matrix.
* `docs/maintenance.md` — the `irmv_maintenance` commands, dry-run rules and
  device ownership.
* `docs/superpowers/plans/` — the phase plans and the per-phase handoff reports
  (a local, untracked directory; the handoff names the commits, the evidence and
  the remaining risks).
