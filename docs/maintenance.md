# Maintenance tool

`irmv_maintenance` replaces the five legacy bench programs with one program and
five subcommands. It parses the whole configuration and its own arguments before
acquiring the device lock and opening a device. Write commands are a dry run
unless executed explicitly.

```
irmv_maintenance --config PATH <subcommand> [options]
```

| Subcommand | Purpose |
| --- | --- |
| `heartbeat-decode` | print fresh feedback per joint, the full 32-bit error, host age, frequency, and unsupported temperature/voltage |
| `motor-load-test` | send a constant torque to one explicitly named joint for a finite duration |
| `motor-load-test-can1` | the same, restricted to a joint whose configured bus has `channel=1` |
| `motor-zero-reset` | disable then reset zero for one explicitly named joint, then verify a fresh read-back |
| `motor-zero-reset-single` | the same, with an exact one-joint selector check |

Options:

- `--joint NAME` — repeatedly accepted for a dry-run inspection, but every
  executed write requires exactly one joint that names the isolated
  single-actuator configuration. There is no "all joints" shorthand: a
  broadcast is refused because the controlled set cannot be proven from the
  protocol.
- `--torque-nm N` — magnitude is checked against `runtime.safety.torque_limits`
  of the selected joint.
- `--duration-ms N`, `--rate-hz N` — load window and send/read rate. The tool
  caps them at 60 000 ms and 1 000 Hz; a larger value is refused before the
  device is opened.
- `--execute` — perform writes. Without it, the plan is printed and no device is
  opened. Multi-axis dry runs are therefore always safe and non-writing.
- `--isolated-bench` — the operator's attestation that the single actuator is
  physically isolated. Every executed write requires it together with
  `--execute`.
- `--verify-position-tolerance-rad`, `--verify-velocity-tolerance-rad-s`,
  `--verify-timeout-ms` — required positive values for zero reset, capped at
  0.5 rad, 5 rad/s and 60 000 ms. Missing, zero, non-finite or larger values are
  refused. The caps are software bounds, not thermal, current or duty evidence;
  the bench still needs external supervision.

## Executed-write arming

An executed write is accepted only when all of the following hold:

1. `--execute` is present.
2. `--isolated-bench` is present.
3. The configuration names exactly one actuator on exactly one bus.
4. The configuration declares no coupled mechanism (parallel ankle).
5. The single `--joint` names that actuator.

The flag is an attestation, not a measurement. Software can check the
configuration shape, but it cannot tell whether another drive shares the same
physical CAN bus or whether the motor is mechanically free. Verify the bench
before every executed run. A multi-actuator configuration is refused before the
device is opened; its dry run remains available and never writes.

`heartbeat-decode` is always read-only: it opens reception, prints samples, and
never enables, sends torque or issues a motor command.

## Feedback contract

A sample is usable only when it is:

- **causal** — a nonzero receive stamp no later than the host monotonic clock;
  a future timestamp is never evidence;
- **fresh** — age no greater than the deployment's
  `runtime.safety.timeouts.feedback_us`;
- **connected** and `valid`;
- **error-free** — `error_code == 0`;
- finite in position, velocity and estimated torque.

The freshness bound comes from the loaded deployment configuration. The tool
does not invent a separate hardware timeout.

## Load test

The selected actuator must deliver usable, connected, error-free feedback before
the tool enables it or sends torque. The wait is bounded by the deployment
feedback timeout. During the load window every frame is preceded by the same
check, and the run stops if feedback is lost or if the configured position or
velocity limit is exceeded. Every non-target slot in every control frame is
zero.

At the end of the window, on SIGINT/SIGTERM, or after a stop condition, the tool
makes a best-effort `zero` torque send, retries it up to three times when the
host refuses it, then sends a best-effort disable. Each refusal is printed: a
zero that never gets accepted is reported as an unconfirmed physical state, and
a refused disable as a motor that may still be enabled. An accepted zero is
still only a host submission, not proof that the drive applied it. An
uncatchable kill cannot promise this cleanup; the runtime's own stop path does
not depend on this tool running.

The tool prints whether each frame was accepted by the host send path. That is
not an acknowledgement from the motor firmware and is not a physical torque
measurement.

## What zero reset proves

1. Before any write the joint delivers **stationary**, usable feedback:
   `|dq| <= --verify-velocity-tolerance-rad-s` plus the feedback contract above.
   A silent, stale, faulted or moving motor writes nothing and reports
   `nothing was written`.
2. The disable command is accepted.
3. A **new** stationary sample arrives after the disable and before the zero
   write. A frame that was already present when the disable was issued is not
   evidence for the reset. If this does not arrive, no zero write is sent and
   the tool reports that the calibration is unchanged by this run and the motor
   may be disabled.
4. The zero-reset command is accepted.
5. A heartbeat **newer than the zero write** satisfies the connection, validity,
   error, causality, freshness, position and velocity requirements. An old
   cached frame, a wrong motor id, a missing frame, a future timestamp or a
   refused send fails the command with a non-zero exit.

The protocol has no independent read-back of a persistent zero register. The
tool therefore reports "fresh readback passed", not "firmware persisted". A
bench reboot and a physical pose check are the evidence for persistence, and
they are recorded in `docs/bench-acceptance.md`.

Failure reporting distinguishes the two possible states:

- no zero write was accepted (preflight, disable or reset refusal) — the
  calibration is unchanged by this tool;
- the zero write was accepted but verification failed or the run was cancelled
  — the calibration may have changed, so the previous zero must not be assumed.

## Device ownership

The tool takes the same exclusive lock as the runtime before opening a device.
The lock is held for the whole time the port is open, including command cleanup
after an exception; the port is closed before the lease is released. Stop the
runtime first. The lock is advisory for unrelated programs, as described in
`docs/hardware-config.md`.

## Building

The program needs the real driver:

```
cmake -S . -B build-real \
  -DIRMV_ENABLE_REAL_BACKEND=ON \
  -DIRMV_BUILD_MAINTENANCE=ON \
  -DIRMV_IRMV_CONTROL_SOURCE_DIR=$PWD/deps/irmv_control \
  -DIRMV_YIS_IMU_SOURCE_DIR=$PWD/deps/yis_imu_driver
cmake --build build-real --target irmv_maintenance
```

The default build does not link a vendor library and does not install this
program.
