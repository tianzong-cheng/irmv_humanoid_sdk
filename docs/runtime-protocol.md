# Runtime protocol (version 4)

The wire contract between `robot_runtime` and a supervision client. Everything
in this document is frozen for the phase: the topics, the QoS, the field layout,
the identity rules and the timing semantics are the ones the implementation and
its real-DDS tests enforce. The IDL is `protocol/execution.idl` (module
`irmv::protocol::wire`), the C++ mirror is `include/irmv/protocol/types.hpp`.

The [external target feed](#external-target-feed) below is a second,
independent contract between an external producer, the runtime and the
application, frozen in its own IDL: `protocol/external_target.idl` and the C++
mirror `include/irmv/protocol/external_target.hpp`. It does not change any of
the five execution messages or topics on this page. The former producer
prepare/authorize lifecycle (`protocol/producer.idl`) has been removed: there is
no registration, preparation, authorization notice or stop notice endpoint.

## Encoding and bounds

* `protocol_version` is `4`. A packet with any other value is rejected
  (`VersionMismatch`) and never changes runtime state. Version 4 adds the
  `ENTER_EXTERNAL` operation and the independent external target feed; version 3
  added the Bench operation, state and no-drive-output action. Topic names and
  QoS of the execution messages are unchanged. Upgrade the runtime and its DDS
  peers together.
* Up to **64 joints** per packet. Collections are fixed-size IDL arrays
  (`JointValues[64]`, `JointFeedback[64]`, `FaultDetail[64]`, `Text64Bytes[64]`,
  `Text256Bytes[256]`) plus an explicit count, so a receiver never allocates for
  an inbound sample and the count is validated against the configuration layout.
* Identities are 16 raw bytes (`Id`). An **all-zero id means "none"**: an
  absent session, producer or runtime filter.
* Text is a count plus fixed bytes: 64 bytes for names/layout ids, 256 bytes for
  reason messages, counted and bounded in **UTF-8 bytes**, not code points.
* Every struct is `@final`; a field that is not listed below does not exist, and
  an unknown joint index outside the effective count is rejected.

## Topics and QoS

Five topics carry the execution contract. The QoS values are frozen; the
runtime creates its readers and writers with exactly these policies, and
`dds_codec_test` reads them back from the live endpoints. The independent
external target feed is a separate topic, not a sixth execution lane; see
[External target feed](#external-target-feed).

| Topic | Direction (runtime) | Reliability | Durability | History | Resource limits (max samples / instances / per instance) | `max_blocking_time` |
|---|---|---|---|---|---|---|
| `irmv/v1/execution_request` | reads | RELIABLE | VOLATILE | KEEP_LAST 32 | 32 / 1 / 32 | 10 ms |
| `irmv/v1/execution_result` | writes | RELIABLE | VOLATILE | KEEP_LAST 32 | 32 / 1 / 32 | 10 ms |
| `irmv/v1/joint_command` | reads | BEST_EFFORT | VOLATILE | KEEP_LAST 1 | 1 / 1 / 1 | – |
| `irmv/v1/robot_state` | writes | BEST_EFFORT | VOLATILE | KEEP_LAST 1 | 1 / 1 / 1 | – |
| `irmv/v1/supervisor_heartbeat` | reads | BEST_EFFORT | VOLATILE | KEEP_LAST 8 | 8 / 1 / 8 | – |

Notes:

* Durability is VOLATILE on every channel: a late joiner is never replayed old
  samples. Nothing survives a restart on the wire, which is why a restarted
  runtime is a new instance and never resumes a previous session.
* The two reliable channels are the request/answer lane, where a lost answer
  must be recoverable by a retry. The status lanes stay best-effort and
  keep-last-1: a stale target or state is worthless. The heartbeat lane is
  best-effort as well but is **queued, not replaced**: the runtime hands the
  state machine every received heartbeat in receive order, up to the eight a
  tick can consume, because only the machine can tell the owner's heartbeat from
  a foreign or reordered one. A full lane refuses the newest sample and counts
  it instead of disposing of an older one.
* `max_blocking_time` is 10 ms on the reliable channels only; every other
  channel never waits, and the control loop never blocks on DDS at all.
* The domain comes from `dds.domain` (or `--domain`), the participant is bound
  to `dds.interface`. CycloneDDS caches the configuration of a domain inside the
  process and the first creator wins; an interface that does not exist makes
  participant creation fail instead of silently using another one.

## Messages

### `ExecutionRequest` — `irmv/v1/execution_request`

The only way a supervisor changes anything. One operation per request, answered
by exactly one `ExecutionResult`.

| Field | Type | Meaning |
|---|---|---|
| `protocol_version` | `unsigned long` | 4 |
| `supervisor_id` | `Id` | the requesting supervisor; the issued session is bound to it |
| `request_id` | `unsigned long long` | request identity, unique per supervisor; the retry key |
| `session_id` | `Id` | the session the request acts on; **empty for `AcquireSession`** |
| `runtime_id` | `Id` | the live instance; any other value, the empty id included, is `WrongInstance` |
| `expected_epoch` | `unsigned long long` | the authorization watermark the requester believes is current |
| `proposed_epoch` | `unsigned long long` | the new watermark a `Tracking` or `EnterExternal` request proposes |
| `producer_id` | `Id` | the source of the target commands (`Tracking` and `EnterExternal`); non-empty for both |
| `fault_id` | `unsigned long long` | the fault a `Reset` clears |
| `operation` | `Operation` | see below |
| `first_command` | `JointCommand` | the first target frame of a `Tracking` request. An `EnterExternal` request carries the selected frame as the proof a simulation phase seals; the ordinary runtime ignores the nested frame and samples that producer's newest raw target itself. Every other operation leaves it unused, and an empty one (`joints.count == 0`) is accepted for them |

### `ExecutionResult` — `irmv/v1/execution_result`

| Field | Type | Meaning |
|---|---|---|
| `protocol_version` | `unsigned long` | 4 |
| `supervisor_id`, `request_id` | `Id`, `unsigned long long` | echo of the answered request |
| `session_id` | `Id` | the session the answer belongs to |
| `runtime_id` | `Id` | the runtime instance that answered |
| `execution_state` | `ExecutionState` | state after the request |
| `output_action` | `OutputAction` | action the runtime applied with it |
| `producer_id` | `Id` | authorizing producer, empty when none |
| `epoch` | `unsigned long long` | the watermark after the request |
| `fault_id` | `unsigned long long` | latched fault, 0 when none |
| `stamp_us` | `unsigned long long` | runtime monotonic stamp |
| `status` | `ResultStatus` | `Applied` or `Rejected` |
| `reason` | `RejectReason` | `REJECT_NONE` when applied |

`Applied` means **the host send path accepted the output that implements the
request**. It is never a device acknowledgement.

### `JointCommand` — `irmv/v1/joint_command`

The continuous target lane, one producer per session.

| Field | Type | Meaning |
|---|---|---|
| `protocol_version` | `unsigned long` | 4 |
| `runtime_id`, `session_id`, `producer_id` | `Id` | routing identity; all three must match the authorized session and producer |
| `epoch` | `unsigned long long` | must equal the current watermark (`EpochMismatch` otherwise) |
| `command_seq` | `unsigned long long` | strictly increasing per producer; older or repeated values are `StaleRequest` |
| `source_state_seq` | `unsigned long long` | the state snapshot the target was computed from |
| `stamp_us` | `unsigned long long` | producer stamp |
| `layout_id` | `Text64` | joint layout the target is expressed in; must match the configuration |
| `joints` | `JointVector` | `count` plus `q`, `dq`, `tau_ff`, `kp`, `kd` arrays |

### `SupervisorHeartbeat` — `irmv/v1/supervisor_heartbeat`

| Field | Type | Meaning |
|---|---|---|
| `protocol_version` | `unsigned long` | 4 |
| `supervisor_id`, `session_id`, `runtime_id` | `Id` | the owner of the session and the instance it talks to |
| `heartbeat_seq` | `unsigned long long` | **strictly increasing**; an equal or older value does not refresh the lease |
| `stamp_us` | `unsigned long long` | sender stamp |

### `RobotState` — `irmv/v1/robot_state`

Published by the runtime as the machine state of record.

| Field | Type | Meaning |
|---|---|---|
| `protocol_version` | `unsigned long` | 4 |
| `runtime_id`, `session_id`, `producer_id` | `Id` | live instance, session and authorizing producer |
| `epoch` | `unsigned long long` | authorization watermark |
| `state_seq` | `unsigned long long` | strictly increasing state sequence |
| `stamp_us` | `unsigned long long` | publication stamp |
| `execution_state` | `ExecutionState` | `BOOT`, `ZERO_TORQUE`, `DAMPING`, `TRACKING`, `FAULT`, `BENCH` |
| `output_action` | `OutputAction` | `OUTPUT_ZERO_TORQUE`, `OUTPUT_DAMPING`, `OUTPUT_TRACKING`, `NO_DRIVE_OUTPUT` |
| `stop_reason` | `StopReason` | why the last stop was applied |
| `fault_id` | `unsigned long long` | latched fault, 0 when none |
| `last_applied_command_seq` | `unsigned long long` | command sequence of the applied target |
| `healthy`, `damping_eligible` | `boolean` | gate results of the last tick |
| `config_id`, `layout_id` | `Text64` | configuration digest and joint layout |
| `feedback` | `FeedbackSnapshot` | `snapshot_seq`, `stamp_us`, `count`, `joints[64]`, `imu` |
| `faults` | `FaultReport` | `count` plus `details[64]` |

`JointFeedback` carries `valid`, `connected`, `q`, `dq`, `tau_est`,
`rx_stamp_us`, `freq_hz`, `error_code`. `ImuFeedback` carries `valid`,
`orientation_rpy[3]`, `angular_velocity[3]`, `linear_acceleration[3]`,
`rx_stamp_us`. `FaultDetail` carries `reason`, `condition`, `joint_index`,
`error_code`, `observed_value`, `limit`, `sample_stamp_us`,
`detected_stamp_us`, `output_action` and a 256-byte `message`; a joint index
that names no joint is the all-ones value. `reason` remains the aggregate
category that drives the fault priority and latch semantics; `condition` refines
it without changing either. A decoder rejects a condition outside the frozen
set.

## Enums

```
ExecutionState { BOOT=0, ZERO_TORQUE=1, DAMPING=2, TRACKING=3, FAULT=4, BENCH=5 }
OutputAction   { OUTPUT_ZERO_TORQUE=0, OUTPUT_DAMPING=1, OUTPUT_TRACKING=2,
                 NO_DRIVE_OUTPUT=3 }
Operation      { ACQUIRE_SESSION=0, REQUEST_DAMPING=1, REQUEST_ZERO_TORQUE=2,
                 REQUEST_TRACKING=3, RESET=4, ENTER_BENCH=5,
                 ENTER_EXTERNAL=6 }
ResultStatus   { APPLIED=0, REJECTED=1 }
```

Reject reasons (frozen set, `REJECT_NONE` for an applied request):

| Reason | Raised when |
|---|---|
| `MALFORMED` | a field violates its bounds: version-independent layout, counts, joint indices, text bounds, missing identity |
| `VERSION_MISMATCH` | `protocol_version` is not 4 |
| `WRONG_INSTANCE` | `runtime_id` is neither empty nor the live instance |
| `WRONG_SESSION` | the addressed session is not the live one (or the operation needs one and none is given), or the request does not come from the supervisor the session is bound to |
| `SESSION_BUSY` | `ACQUIRE_SESSION` while another supervisor owns the session |
| `STALE_REQUEST` | a command or request sequence that is not strictly newer than what was already accepted |
| `REQUEST_CONFLICT` | the same `request_id` of the same supervisor with a different payload |
| `EPOCH_MISMATCH` | `expected_epoch` does not equal the watermark, or `proposed_epoch` does not exceed it |
| `INVALID_TRANSITION` | the operation is not allowed in the current state |
| `INVALID_COMMAND` | the target payload is invalid for the configured layout or command bounds (unknown or repeated joints, non-finite values, count mismatch, velocity/gain/feed-forward bound, or a configured in-session slew bound) |
| `STALE_SOURCE` | the source state the target was computed from is older than the source-state deadline |
| `DISCONTINUITY` | the first frame, or a jump beyond the configured continuity limits |
| `RECOVERY_NOT_READY` | the request needs the recovery/healthy window that has not elapsed yet |
| `FAULT_MISMATCH` | a `RESET` that does not match the latched fault (instance, session, `fault_id`) |
| `WRITE_FAILED` | the backend refused the torque write implementing the request |
| `QUEUE_FULL` | the bounded handoff queue had no room for the sample |

Fault reasons: `FAULT_NONE`, `BOOT_FAILED`, `FEEDBACK_INVALID`, `DRIVER_ERROR`,
`IMU_INVALID`, `JOINT_POSITION_EXCEEDED`, `JOINT_VELOCITY_EXCEEDED`,
`COMMAND_INVALID`, `FAULT_WRITE_FAILED`, `PROTOCOL_EXHAUSTED`.

Fault conditions (fixed values, `FAULT_CONDITION_NONE=0`):
`FAULT_CONDITION_NONE`, `FAULT_CONDITION_UNSPECIFIED`,
`FAULT_CONDITION_JOINT_DISCONNECTED`, `FAULT_CONDITION_JOINT_FEEDBACK_INVALID`,
`FAULT_CONDITION_JOINT_FEEDBACK_NON_FINITE`,
`FAULT_CONDITION_JOINT_FEEDBACK_STALE`, `FAULT_CONDITION_JOINT_FREQUENCY_LOW`,
`FAULT_CONDITION_JOINT_DRIVER_ERROR`, `FAULT_CONDITION_JOINT_POSITION_EXCEEDED`,
`FAULT_CONDITION_JOINT_VELOCITY_EXCEEDED`,
`FAULT_CONDITION_IMU_FEEDBACK_INVALID`,
`FAULT_CONDITION_IMU_FEEDBACK_NON_FINITE`, `FAULT_CONDITION_IMU_FEEDBACK_STALE`,
`FAULT_CONDITION_FEEDBACK_SHAPE_INVALID`, `FAULT_CONDITION_BOOT_FAILED`,
`FAULT_CONDITION_COMMAND_INVALID`, `FAULT_CONDITION_PROTOCOL_EXHAUSTED`,
`FAULT_CONDITION_PRIMARY_WRITE_FAILED`,
`FAULT_CONDITION_FALLBACK_WRITE_FAILED`.

Stop reasons: `STOP_NONE`, `STOP_REQUESTED`, `COMMAND_TIMEOUT`,
`SOURCE_STATE_TIMEOUT`, `SUPERVISOR_TIMEOUT`.

## Identity, sessions and the authorization watermark

* The runtime has one identity (`runtime_id`) per process run and publishes its
  `config_id` (a digest of the configuration in effect, domain included) and
  `layout_id`. A restarted runtime is a **different instance** with an empty
  session: packets of the previous instance are answered as foreign and never
  re-authorize anything.
* `ACQUIRE_SESSION` is the only bootstrap. It is accepted **only with an empty
  `session_id`** (a bootstrap that carries one is `MALFORMED`), is answered by
  the runtime with the session it created, and binds that session to the
  requesting supervisor. A second supervisor asking for a session while one is
  owned gets `SESSION_BUSY`.
* A retry of the same `ACQUIRE_SESSION` with the same `request_id` from the same
  supervisor returns **the same session** without creating a second one; the
  same retry rule covers the answers of every other operation (a lost result is
  recoverable without re-authorizing anything).
* Every other operation is answered only for the supervisor the session is bound
  to. A request that echoes the session id of another supervisor is answered
  `WRONG_SESSION` before the request record is consulted: it is not recorded as
  that session's newest request, it does not move the request watermark, and it
  changes no authorization - whether it asks for `TRACKING`, a stop or a
  `RESET`. The runtime's own stop is not a request and carries no supervisor
  identity at all (see "Control loop and telemetry").
* The supervisor lease expires **300 ms** after the last accepted heartbeat, and
  only a **strictly increasing** `heartbeat_seq` refreshes it. Losing the lease
  revokes the session.
* The authorization watermark (`epoch`) is monotonic. A `Tracking` request must
  carry `expected_epoch` equal to the published watermark and `proposed_epoch`
  strictly greater than it; the accepted target then carries the new epoch.
  A stop (`REQUEST_DAMPING`, `REQUEST_ZERO_TORQUE`, a timeout, a fault) advances
  the watermark **even when the execution state does not change**, so a target
  captured before the stop can never be replayed after it.
* A stop accepted in a control tick owns that tick: a `TRACKING` request handled
  later in the same tick is answered `INVALID_TRANSITION`, even when it carries
  exactly the watermark the stop produced and a continuous first frame. The rule
  expires with the tick - the next tick authorizes the same frame - and refused
  traffic never triggers it.
* A `TRACKING` request from the producer that already owns the authorization is
  an ordinary guarded re-authorization: `expected_epoch`, `proposed_epoch`, the
  first frame and the continuity bounds decide it, so a component entering a new
  behaviour execution stage moves to a new epoch per the rule above without a
  `DAMPING` stop in between. Producer identity is a component, not a mode. The
  old epoch stops being executable the moment the switch is committed, and a
  true replay is answered from the stored result without re-authorizing.

### Entering External

`ENTER_EXTERNAL` is the one operation that admits an external target producer.
It is accepted only from an established `Tracking` context that is not already
external (the application's `Ready` hold is such a context in the lower layer),
carries a non-empty `producer_id`, the current `expected_epoch` and a strictly
greater `proposed_epoch`. The request is refused as `InvalidTransition` from any
other execution state or from an already expired command or source-state
deadline, as `StaleRequest` while the supervisor lease is already invalid, and
as `EpochMismatch` when a watermark guard fails.

The runtime re-checks the selected source at execution time. For a normal
runtime it samples the newest raw target of exactly that producer, not the
nested `first_command`, and requires the target to be fresh, to reference a
state generation the runtime still retains inside
`runtime.timeouts.source_state_us`, to pass every command bound, and to satisfy
the ordinary first-frame continuity checks. A missing or expired target, an
unadoptable sequence or a stale source reference is `STALE_SOURCE`; an invalid
frame is `INVALID_COMMAND`; a jump beyond the continuity limits is
`DISCONTINUITY`. A refused entry changes no authorization and the existing
`Ready` hold keeps its output.

Only a fully accepted entry commits the producer identity, the new epoch, the
gate's first target and the adopted-sequence watermark, atomically. From then on
only newer targets of that pinned producer instance are adopted into that
epoch. Other producers never join the output channel, cannot refresh the
pinned producer's watchdog, and cannot replace it in place. A producer restart
creates a new process instance identity, so it cannot continue the old
authorization even when its display name is the same. A local `TRACKING`
authorization, an explicit stop, a fault or the loss of the session ends the
external ownership; it is never transferred to another source automatically.

`ENTER_BENCH` is accepted from `ZERO_TORQUE` in Real and Sim. It latches out
motion before disabling drive output. Real submits individual drive-disable
requests; Sim holds virtual actuator input disabled without stopping feedback
or lockstep progress. A failed disable submission does not release the latch.
No request re-enables control in `BENCH`; the runtime must restart. Real
standby heartbeats are firmware-mode evidence, not electrical isolation.

Across backends, runtime position and speed protection use measured joint
feedback (`JointPositionExceeded` and `JointVelocityExceeded`). Position targets
are not bounded by the configured position range, so a tracking or external
target may command outside it while actual feedback positions remain protected.
Every accepted tracking frame is still bounded per joint: its target velocity
may not exceed `target_velocity_limits`, its `kp`/`kd` may not be negative or
exceed `runtime.safety.command_limits`, and its feed-forward torque may not
exceed the configured `tau_ff` bound and `torque_limits`. A frame outside any
bound is rejected as `InvalidCommand`; it is never clamped or partially applied.
The torque the runtime computes for an accepted frame is still limited to
`torque_limits` before it is sent.

The continuity bounds (`runtime.continuity.{position,velocity,torque}_delta`)
apply only when a `Tracking` context is authorized: the first frame is compared
with the measured feedback and with the degraded output it replaces. They are a
separate entry/reauthorization check, not a continuous slew limit on later
frames of the same context. `runtime.continuity.enforce` defaults to `true`;
setting it to `false` skips that entry/reauthorization guard only. Absolute
command bounds, source freshness and the measured-feedback protections stay in
force. A deployment may opt into a per-frame limit with
`runtime.safety.command_slew_limits`: each later frame is then compared with the
last accepted target of the same authorization over the runtime-clock interval
since it was accepted. All frames processed in one tick share that committed
baseline and interval, so several in-budget updates are accepted with the last
one winning; their changes cannot accumulate. `position_rate` and
`velocity_rate` bound the target
changes; `torque_rate` bounds the change of
`kp*(q_target-q)+kd*(dq_target-dq)+tau_ff` at the same measured feedback, so
gain-only and combined target/gain changes are included. The last bound is a
command-induced torque rate, not an actuator or feedback-induced torque bound;
every written torque remains limited by `torque_limits`. A frame beyond any
bound is rejected as `InvalidCommand`, does not refresh the command deadline or
advance the accepted target, and faults the owning session. The section is
absent unless explicitly configured, and no guessed Real rates are shipped. The
application's `target_velocity_limits` also bound initialization trajectories,
and they are the same runtime command rejection threshold described above.

## Timeouts and fallbacks

| Deadline | Measured from | Default | On expiry |
|---|---|---|---|
| command | the **transport receive stamp** of the accepted frame | 100 ms | `Tracking` → `Damping`, session kept, `STOP_COMMAND_TIMEOUT` |
| source state | the stored generation time of the last accepted state sequence | 150 ms | `Tracking` → `Damping`, session kept, `STOP_SOURCE_STATE_TIMEOUT` |
| supervisor lease | the last accepted strictly-increasing heartbeat | 300 ms | session revoked: `Tracking` → `Damping`, `STOP_SUPERVISOR_TIMEOUT`; `Damping`, `ZeroTorque` and a latched `Fault` keep their output |
| feedback | the sample receive stamp | 20 ms | feedback invalid → fault |
| IMU | the sample receive stamp | 20 ms | IMU invalid (only when the configuration requires it) |
| boot grace / healthy window / boot deadline | process start | 1 s / 100 ms / 2 s | boot failure → `FAULT` |
| recovery window | the last fault transition | 100 ms | the `RESET` of a matching fault clears it |

For Fake and Sim, the boot grace covers a missing first sample with no
receive stamp, no driver error and the documented default zeros. Such a
sample keeps `BOOT` unhealthy. Once observed, a subsequent loss faults
immediately. The normal boot deadline applies. The required IMU follows
its ordinary grace and validity checks on all backends.

Real starts in receive-only `BOOT` with `NoDriveOutput` and no writes.
A missing first frame, later disconnect, stale motor sample, low frequency
or excessive skew between paired actuators restarts the healthy window.
The runtime keeps publishing telemetry with `healthy=false` during these
gaps. Affected pairs cannot supply a logical pose. Driver errors are reported
as warnings without invalidating measurements or latching a fault. Invalid
connected measurements unrelated to a pair timing gap, non-finite data
and measured limit violations remain faults. Future timestamps still prevent
readiness and fault after the ordinary grace.

**The authorized motor wait has no overall deadline.** While it is pending,
communication can recover without Reset and activation can follow automatically.
Cancel an unattended start. The launcher renews its startup timeout on each
periodic motor report and requests shutdown if the runtime goes silent.

All motors and the required IMU must satisfy the configured healthy window
before the runtime submits zero, enables the motors and submits zero again.
Full feedback checks apply on the first tick after activation, even inside
the original startup grace. The bounded self-check then requires another
healthy window under zero-torque writes before `ZeroTorque` and application
Standby. Shutdown before activation sends no motor commands.

During Real startup the launcher distinguishes three runtime reports.

| Runtime report | Launcher response |
|---|---|
| `startup ready` | Start the application for the normal Standby handshake. |
| `startup fault: …` | Keep the live Real runtime and start supervision in Fault. |
| `startup failed: …` | Abort launch and request runtime shutdown. |

A safety fault latches on the triggering tick, before the launcher starts
the application. The supervisor can acquire a session in Fault. In
receive-only Fault the runtime sends no commands. After healthy recovery,
a matching explicit Reset returns it to Boot for the full activation checks.
An already activated runtime keeps its normal Fault output and Reset path.
A failure inside the activation sequence still ends the runtime and cannot
start supervision. Fake startup fault handling is unchanged.

The command deadline is deliberately anchored to the transport receive stamp,
not to the sender's `stamp_us`: a delayed packet is judged by when the runtime
received it. A stalled producer therefore costs the session its target, not its
session; a dead supervisor costs it the session. These are the only fallbacks an
external context gets: the pinned producer's silence expires the command or
source-state deadline, `Tracking` returns to `Damping`, and no other source is
substituted or adopted automatically.

## External target feed

`irmv/v1/external_target` is the independent feed of an external producer. A
producer reads `RobotState` (read-only) and publishes an unarmed target
suggestion continuously while it has valid robot state and a valid reference of
its own; it never acquires a session, never proposes an epoch, never publishes
`irmv/v1/joint_command` and never receives a lifecycle notice. The feed is not
an execution message and reading it grants nothing: only an accepted
`ENTER_EXTERNAL` request can move the robot. The wire layout is
`protocol/external_target.idl`, the C++ mirror is
`include/irmv/protocol/external_target.hpp`, and its protocol version is
`1`, independent of the execution protocol version.

### Topic and QoS

| Topic | Direction | Reliability | Durability | History | Resource limits (max samples / instances / per instance) | `max_blocking_time` |
|---|---|---|---|---|---|---|
| `irmv/v1/external_target` | producer → runtime and application | BEST_EFFORT | VOLATILE | KEEP_LAST 1 | 64 / 64 / 1 | – |

Notes:

* The topic is keyed by both `runtime_id` and `producer_id`, so each complete
  source has its own keep-last-1 instance. A later target of one producer can
  never overwrite another producer's newest sample.
* Best effort and volatile are the newest-value policy: an older sample that
  lost the race is worthless, and waiting for one would only delay the next.
* The DDS reader holds up to 64 keyed instances, which is deliberately more than
  the catalog's fixed capacity of 8 full source identities. An excess producer
  therefore reaches the catalog and becomes an observable pressure event instead
  of being trimmed silently inside DDS.

### Packet

| Field | Type | Meaning |
|---|---|---|
| `protocol_version` | `unsigned long` | `1` for this feed |
| `runtime_id` | `Id` (key) | the live runtime instance the target describes |
| `producer_id` | `Id` (key) | producer process instance; a process-lifetime random value, not a display name |
| `_sequence` | `unsigned long long` | strictly increasing target sequence of this producer (the C++ field is `sequence`) |
| `source_state_seq` | `unsigned long long` | the `RobotState.state_seq` the target was actually computed from |
| `stamp_us` | `unsigned long long` | the producer's host-monotonic send time |
| `layout_id` | `Text64` | the joint layout the target is expressed in |
| `joints` | `JointVector` | `count` plus `q`, `dq`, `tau_ff`, `kp`, `kd`; radians and the protocol's units |

A sample is structurally valid only when the version is `1`, both identities
are non-zero, both sequences are greater than zero, the text count and joint
count are within their wire bounds, and every value of every used joint is
finite. A sample that fails any of these is discarded whole and never partially
applied. An old or zero `stamp_us` is not a malformed sample; it is stale, and
the catalog classifies it as such.

### Freshness and discovery

Two clocks travel with a sample and mean different things. `stamp_us` is the
publisher's provenance; the SDK transport additionally stamps its own local
monotonic receive time when it reads the sample. A target is eligible only while
both are inside the freshness window (250 ms by default in the protocol layer;
the application uses the runtime's command deadline). A cached or replayed
sample cannot extend either deadline, and a duplicate sequence retains the
cached sample and its original receive time.

The catalog stores at most 8 complete source identities and the newest valid
target of each. Its capacity is fail-closed: a live entry is never evicted to
make room for a new identity, and while the resulting discovery-pressure fence
is active, selection refuses to call any apparent single entry unique because
the denied identity could still be a candidate. `LatestFor` on an exact
identity deliberately ignores the fence so an active owner keeps receiving its
own continuations. Discovery answers three cases only: no eligible source,
exactly one, or ambiguous; there is no global-newest fallback.

### Operator entry and fallback

`start_external` is an application input action, default key `g`, accepted only
from the `Ready` behaviour (a fresh lower `Tracking` hold). At the press the
application enumerates the eligible sources visible at that decision instant.
Eligibility means a fresh structurally valid target for this runtime and
layout, the configured joint count, joint targets inside the runtime's bounds,
and a `source_state_seq` that names a state the runtime has published and still
retains. Zero eligible sources or more than one refuse that attempt: no request
is sent, the `Ready` hold keeps its output, no fault is latched and nothing is
armed for a later press. The status line reports `external=refused`.

Exactly one eligible source becomes the candidate. The application sends
`ENTER_EXTERNAL` under that full producer instance identity; the runtime
re-checks the source and commits the producer, epoch and first target only if
every guard in [Entering External](#entering-external) passes. A later producer
never joins the adopted context, cannot refresh its watchdog and cannot replace
it. A producer restart is a new process instance and cannot resume the old
epoch.

When the pinned source stops publishing, its targets age out and the runtime's
own command or source-state watchdog ends the context: `Tracking` falls back to
`Damping`, the session is kept, and `RobotState.stop_reason` names
`STOP_COMMAND_TIMEOUT` or `STOP_SOURCE_STATE_TIMEOUT`. The application follows
that lower fallback into `Damping`; it does not substitute the local policy, does
not retry and does not admit another producer. Recovery is deliberate: a new
initialization to `Ready` and a new press of `start_external`, which starts a new
selection and a new epoch. A loss of the supervisor lease, an explicit stop or
a fault follows the same rule against automatic takeover.

The runtime remains authoritative for every limit, continuity check, source
state, watchdog and fault rule. The application's pre-checks only reject a
reference it already knows the runtime would refuse; they never authorize a
frame the runtime would not accept.

### Simulation

The Sim runtime has no direct raw-feed listener. The application is the one that
observes the feed, and it stages at most one unseen target of the pinned source
per application phase, inside the existing phase manifest and after the normal
inventory, permit and message-consistency checks. A target whose source-state
reference is already stale is rejected before the phase is sealed. The staged
frame reaches the runtime through the protected execution lane and the runtime
adopts it with the phase's logical stamp; the producer never participates in a
simulation tick or phase and is never sent one. Limits, continuity, source-state
and command watchdogs still run in the runtime. No new target in a phase is not
an error and does not refresh the watchdog; a lost source falls back exactly as
in Real.

## Faults

A fault latches. Before Real activation, the runtime stays receive-only
with `NO_DRIVE_OUTPUT`. Otherwise it commands `OUTPUT_ZERO_TORQUE` from the
first fault tick. It stays in `FAULT` until a `RESET` for **this** fault
(`runtime_id`/`session_id`/`fault_id` match) is accepted after a continuous
**100 ms healthy window**. The accepted reset returns a receive-only runtime
to `BOOT` and other runtimes to `ZERO_TORQUE`. A fault is never cleared by a stop, a timeout or the exit of the
process. A latched fault never permits damping. When an application-side
fault can request a stop of a healthy runtime, it requests `ZERO_TORQUE`
without clearing the application's fault latch.

## Control loop and telemetry

The control loop runs at `runtime.control_hz` (500 Hz in the fake deployment)
against an absolute deadline, publishes one `RobotState` per tick and reads no
clock inside the state machine. Logging is **not** part of this protocol: the
runtime writes structured records to stderr and to a rotating local log file
(`telemetry.*`), and a blocked log consumer can only cost log records, never
control ticks. Its own diagnostics - including the clean-shutdown summary - are
written without waiting for a reader, so a jammed stderr pipe can cost a
diagnostic but never the safe exit.

On Real, a decoded drive heartbeat Mode is an internal diagnostic, not an
`RobotState` or wire field and not an enable acknowledgement. Each tick compares
the Mode sampled in that tick's feedback snapshot with the last Mode this process
observed for the same physical actuator. The first sampled Mode and each later
change attempt one INFO `drive_mode_observed` or `drive_mode_changed` record; an
unchanged Mode, including a repeated snapshot, is silent. The configured log
level or a full logger queue can drop the attempt, which costs a diagnostic and
never the tick. Each attempt carries the logical slot and joint, the physical
CAN `bus` and `motor_id` of the actuator that reported the Mode (the AB actuator
when a parallel ankle is active in PR space), the decoded `mode`, the previous
Mode when there is one, the original
frame `rx_stamp_us`, its `age_us` when the stamp is causal, and
`fresh: true|false` computed against
`runtime.safety.timeouts.feedback_us` at that tick. A stale or future receive
stamp is reported as stale, never dropped or relabelled as current. The
diagnostic allocates nothing and never blocks the control tick. It reports what
the drive said; it does not infer that a host enable or disable took effect.

The runtime also stops itself when the process is told to leave. That local stop
is **not** a protocol message: it carries no supervisor identity, it is never
answered by an `ExecutionResult`, it never displaces a received stop, and it
never clears a latched fault. It reaches `ZERO_TORQUE` from `DAMPING` and
`TRACKING` only, and a normal stop requires that state and a host-accepted
torque write. A receive-only Real runtime exits on signal without sending
a motor command. When signaled in `FAULT`, Fake and activated Real runtimes
attempt zero torque and shut down without clearing the fault or waiting for
reset. Orderly process shutdown returns zero even if the zero-torque write
was refused; the shutdown diagnostic reports the host write result separately
and does not claim a physical stop. Simulation still requires its coordinator's
shutdown proof.

## Recorded runs

Recording is local and is not part of the wire contract. When
`telemetry.recorder.enabled` is true, the runtime and the application each open
an independent recorder under `telemetry.recorder.directory` (a `null`
directory means the log directory), and each writes a run directory of its own.
Neither process waits for the other's disk, and neither stream is a superset of
the other. The application's velocity recorder creates its configured base
directory recursively when it is missing, then its own uniquely named run
directory below it; the runtime recorder still requires its base to exist.

| Writer | Directory | Contents |
|---|---|---|
| `robot_runtime` | `run_<monotonic-microseconds>` | `meta.json`, `index.json`, `chunk_<n>.bin`, `sessions.json`, `faults.jsonl` |
| `application` | `app_run_<UTC>_<process-id>-<counter>` | `meta.json`, `velocity.jsonl`, `index.json`, `policy_sessions.jsonl` |

Both use the configured `telemetry.recorder.sample_hz`, which must divide
`runtime.control_hz` exactly when the runtime records. That shared number is
**not** a shared clock: the runtime records control ticks on its own stride, and
the application records the body-velocity intent it held on its own sampling
deadlines. The two phases start independently, and a dropped or delayed sample
is never replayed. Rows of the two directories are therefore never paired by
row index; association uses the monotonic stamps plus the identities below.

### Runtime run: schema 4

`meta.json` declares `schema_version: 4`, the configuration and layout digests,
the backend, `control_hz`, `sample_hz`, the joint count and names, the units,
the build revision, and the clock identity. A reader that finds schema 3 or any
other value refuses the run by name instead of reinterpreting its bytes; the
chunk layout, the row width and the validity block changed in schema 4.

Each chunk row is one coherent control tick: the published state, the command
in force, the feedback that tick used and the output it produced. The exported
columns and their units are:

| Columns | Meaning and unit |
|---|---|
| `stamp_us`, `state_seq` | controller monotonic time (µs) and published state sequence |
| `execution_state`, `output_action`, `stop_reason` | protocol enums, numeric |
| `fault_id`, `healthy`, `damping_eligible` | latched fault identity and the tick's gate results |
| `command_present`, `producer_id`, `epoch`, `command_seq`, `source_state_seq`, `command_rx_us` | the command identity in force; `command_rx_us` is the host receive time (µs) |
| `feedback_seq`, `feedback_stamp_us`, `feedback_valid`, `imu_valid` | feedback identity and validity |
| `imu_orientation_rpy` | roll, pitch, yaw in that order, rad |
| `imu_angular_velocity` | rad/s |
| `imu_linear_acceleration` | m/s² |
| `imu_rx_stamp_us` | host monotonic receive time of the IMU frame, µs |
| `send_accepted`, `output_valid` | the host send path's answer and whether this tick produced an output |
| `q`, `dq`, `tau_ff` | applied target: rad, rad/s, Nm |
| `kp`, `kd` | gains: Nm/rad, Nm·s/rad |
| `measured_q`, `measured_dq` | measured feedback: rad, rad/s |
| `measured_tau_est` | torque estimate the feedback carried, Nm |
| `output_torque` | torque the output stage asked the backend to apply, Nm |
| `joint_valid` | the raw per-joint validity flag, one byte per joint in the chunk |

The metadata states the limits of what the recorder knows:

* **IMU conventions.** `orientation_rpy` is roll, pitch, yaw in radians and the
  other two vectors are rad/s and m/s², but the driver contract fixes neither
  their axis frame, their axis order, nor whether `linear_acceleration`
  includes gravity. `meta.json` writes those as `unknown`; the recorder does not
  transform or guess at a measurement.
* **Torque estimate.** `measured_tau_est` is the estimate carried by the
  feedback snapshot, not a torque sensor reading. It is not the commanded
  torque (`output_torque`) and not evidence that a motor produced anything.
* **Validity.** A false `joint_valid` always means a gap. Studio normally
  also requires `feedback_valid` for measured position, velocity and estimated
  torque. In Real Boot and Fault it plots individual valid joints even when
  the whole snapshot is incomplete. This display rule applies to the live
  tail, recorded ranges and cursors. It never changes runtime readiness.
* **Send result.** `send_accepted` is the host send path's answer, never a
  device acknowledgement. `output_torque` is what this tick asked the backend
  to apply.

`sessions.json` records the authorization contexts the runtime adopted (runtime,
session, producer, epoch, first-command gains and timestamps). The runtime holds
no model, so its `model_sha256` is always the literal `unknown`; the model
digest belongs to the application and travels in the application's own sidecar.

### Application run: velocity schema 1

The application's `meta.json` declares `schema` = `irmv.application_velocity`,
`version` = `1`, `sdk_git_sha`, `build_manifest`, the application and runtime
configuration digests, the layout, the sample rate, the loop period and whether sampling was
paced by the deadline, the clock identity, the units and an explicit model
block. `model.status` is `loaded` (local model: the actual file name, path and
SHA-256), `none` (no configured local source) or `unloaded` (local source
without a loaded model). Only `loaded` carries a name, path or digest; the
others carry `null` rather than a fabricated model identity. An External mode is
entered by key and does not change the configured source or invent a model
block; a confirmed external context is recorded in `policy_sessions.jsonl` with
the producer process instance and the gains of its adopted first frame.

`index.json` carries the row counts, loss spans, final `complete` marker and an
optional bounded summary of distinct known `(runtime_id, session_id)` pairs
(`identities`, `identities_complete`). Older indexes without the summary remain
readable; Studio falls back to streaming the rows when it is absent or marked
incomplete.

`velocity.jsonl` has one row per accepted sampling deadline: `stamp_us`,
`sample_seq`, `identity_known`, `runtime_id`, `session_id`,
`latest_state_seq`, `forward` (m/s), `lateral` (m/s) and `yaw` (rad/s). Before
the runtime is discovered, or before a session exists, `identity_known` is false
and the identities are the all-zero value. The index reports the rows, the loss
spans (`queue_full`, `write_failed`) and a final `complete` marker.
`policy_sessions.jsonl` sits in the same `app_run_*` directory and carries the
application's own model/gain/identity facts per confirmed context. Each line
declares `schema` `irmv.policy_session` and `version` 2 (`model.name` was added
in version 2; other versions are refused by the reader).

### Association and clock identity

Both metadata files carry
`clock = {"clock": "linux_clock_monotonic", "boot_id": "<kernel boot id>",
"available": true|false}`. `linux_clock_monotonic` is a per-boot counter, so
stamps are comparable only when the two runs declare the same clock and the same
boot id. Association additionally requires the runtime record's own session
identity (`runtime_id`, `session_id` in `sessions.json`) to appear in an
application row with `identity_known: true`. The tools apply exactly these
rules:

* both metadata files must declare the same boot id, and both clock identities
  must be available;
* rows of another runtime instance, session or unknown identity are excluded
  and counted, never merged;
* if no row matches, association is refused with the reason, and the runtime
  archive is still written without application columns.

There is **no cross-host clock synchronisation**. Two hosts have unrelated
monotonic counters even if their boot-id strings happen to match, and a run
whose boot id could not be read cannot be associated automatically. Nor is
there any retry, interpolation or padding of a missed sample: an absent sample
is a gap, not fabricated history.

### Fault history

`RobotState.faults` remains the protocol's state of record: it reports the
**first latched fault** (one identity and its detail) and does not change until a
matching Reset clears it. `faults.jsonl` is the runtime's separate observation
history of every distinct condition established by the safety checks:

* it is an occurrence stream, not a level: the first appearance of a key is a
  line; a sustained condition is not repeated on later ticks; after it
  disappears for at least one tick, a recurrence is a new line;
* a disconnected joint contributes `JointDisconnected`, not additional faults
  for the missing sample's validity, age, frequency, position, or velocity.
  Independent driver errors and faults on other joints are still reported;
  a driver error is a warning observation and never latches a fault on its own;
* the key is `{condition, joint_index}`; driver-error and write-failure keys
  additionally include `error_code`, so a different driver error is a new
  occurrence while the same one persists;
* each line carries `schema_version: 1`, the fault line's own version (separate
  from the binary chunk schema 4), `record_seq` (the runtime's ordinal),
  the published `runtime_id`/`state_seq`/`fault_id`, the numeric reason and
  condition with their stable names, the full `FaultDetail`, and both the
  human-readable `message` and `message_hex` (the exact raw bytes);
* non-finite `observed_value`/`limit` values are the explicit JSON strings
  `"NaN"`, `"+Inf"` and `"-Inf"`; `null` is never used for a measurement.

The index's `faults` block accounts for what did not become a row:
`generation_dropped` (the observation batch could not enumerate it),
`queue_dropped` (the recorder handoff was full) and `write_failures` (the line
was accepted but could not be written), each with its loss spans in `losses`.
A fault occurrence can therefore be missing while the run is otherwise readable;
the loss table names the record-sequence range and the reason.

The completion marker means the worker finalized the stream: the index carries
`faults.complete: true` and no accepted line failed to write. A killed run has no
finalized marker (its index says `complete: false` and carries an empty fault
loss table), so its fault history must be treated as incomplete even when the
lines that exist are well-formed. The same rule applies to the sample chunks:
`read_record` reports `complete`, `truncated` and `corrupt` separately, and a
chunk that fails its header or payload CRC contributes no rows.

### Reading and exporting

`read_record` dispatches on the run's `meta.json` and prints one JSON object per
row followed by a summary line. It refuses an unknown schema or a metadata file
that declares neither stream rather than guessing. It only reads; it opens no
DDS endpoint.

```bash
# Runtime run: sample and fault rows in [from, to), then the summary.
build/read_record --run logs/run_<id> --from-us 1000000 --to-us 2000000
build/read_record --run logs/run_<id> --summary-only

# Application run: velocity and policy-session rows, then the summary.
build/read_record --run logs/app_run_<UTC>_<unique> --from-us 1000000 --to-us 2000000
build/read_record --run logs/app_run_<UTC>_<unique> --summary-only
```

`--from-us` is inclusive and `--to-us` exclusive, both on the row's monotonic
`stamp_us`; omitting them reads the whole run. Fault rows are filtered by
`detected_stamp_us`; a velocity row by its `stamp_us`. The summary reports
`rows_in_range`, the first and last stamps and sequences, every gap or loss,
`complete`, `truncated` and `corrupt`; non-finite values in rows are the same
explicit strings the fault file uses.

`tools/record_to_npz.py` converts a runtime run through `read_record` (never a
second decoder) into a NumPy archive:

```bash
# Runtime run alone.
python3 tools/record_to_npz.py logs/run_<id> run.npz --reader build/read_record

# Runtime run plus an associated application run.
python3 tools/record_to_npz.py logs/run_<id> run.npz \
  --reader build/read_record \
  --application-record logs/app_run_<UTC>_<unique> \
  --from-us 1000000 --to-us 2000000
```

The window selects the exported runtime, fault and application rows exactly as
`read_record` does. Association and hold-forward are computed over the whole
application recording first, so a runtime row at the start of the window can
still use an application sample taken before it. `velocity_*` arrays carry the
selected application rows (each with its own length, not the runtime row count);
`velocity_hold_forward/lateral/yaw` are attached to the runtime rows and are
`NaN` outside a contiguous recorded segment, including before the first sample,
past one planned period after the last, and across an indexed loss or cadence
gap. `fault_*` arrays likewise have their own length, and a joint-less fault uses
`-1` rather than an object. `association_ok` and `association_reason` state
whether the application stream joined; a refused association still exports the
runtime archive and names the reason.

### What a run does not prove

* `sdk_git_sha` identifies the commit `HEAD` of the build's source tree when
  that tree is the Git root. Without Git, a repository root or a commit, the
  value is `unknown`, never a guessed hash.
* `build_manifest` is one JSON object with schema `irmv-build-manifest/2`.
  It names `sdk_git_sha`, `source_dirty` (`TRUE`, `FALSE` or `unknown`, ignoring
  untracked files), the release gate (`clean_gate: required|off`), the build
  type and compiler, and the flags that produced this binary:
  `flags.real_backend`, `flags.application`, `flags.maintenance` and
  `flags.sanitize`. Dependency identity is explicit: CycloneDDS version and
  C/CXX commits, the nlohmann/json commit, and `onnxruntime` as
  `{used,version,sha256}` where `used: false` carries neither a version nor a
  digest.
  `hardware` describes what the configure actually validated. A fake-only build
  records `{"backend":"fake"}` and claims no vendor input. A Real build records
  `{"backend":"real", "pins_file", "pins_sha256"}` and the effective paths and
  commits of `irmv_control` and `yis_imu_driver`, plus the `vendor_library`
  path, SHA-256 and ELF machine. With the `robot` preset's clean gate enabled,
  configure and each build reject unknown or dirty tracked sources. The build
  also rechecks the verified hardware checkout identities and pins/vendor
  digests before generating the identity; a developer build without the gate
  records the configure-time hardware inputs.
* `robot_runtime --build-manifest` and `application --build-manifest` print that
  object and exit before any configuration is loaded, any DDS participant is
  created or any device is opened. The same manifest is embedded in runtime and
  application run metadata; neither the flag nor the metadata proves that the
  binary on disk is the one that produced a recording.
* No write is fsynced. A crash can lose recent lines and leaves the completion
  marker false; durability is not promised.
* The recorder and the exported stamps describe this host and this boot. They
  are not synchronised with another host, a device clock or a wall clock.
* The Fake backend has no physical-execution evidence: `send_accepted` and
  `output_torque` describe the host send path, never a motor.
