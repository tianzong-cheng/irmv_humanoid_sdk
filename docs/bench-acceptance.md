# Bench acceptance record

Status: **software verification in progress; no real-device item is accepted.**
Every hardware row below is `NOT RUN` until a field operator records the
evidence in `.superpowers/phase4/<run>/`.

## Evidence identity

| Item | Value |
| --- | --- |
| Branch | `feat/real-backend-maintenance` |
| Baseline | `main@425290f58735cd0deb16585dc1c9f28f4c1b66f6` |
| IRMVControl | `0f161dbeeb1837497a00e119b08e996b03a21074` (local pin) |
| YIS | `4dda95fddbaee3756c15a22924d3e4058fa883c8` (local pin) |
| Vendor library | SHA-256 `56beee8e...f0b2c`, x86-64 |
| Synthetic config | `tests/support/hardware/real_two_joint.json` (**not a machine config**) |
| Real config | none yet; values are unverified |

## Software verification

The software results below are historical, for the baseline identified above.
They do not verify the current install bundle, arming gate or maintenance
restrictions, and none are hardware acceptance.

| Check | Result | Evidence |
| --- | --- | --- |
| Configuration accepts a real pair and rejects partial/duplicate/non-finite mappings | PASS | `hardware_config_test` |
| Device lease excludes a second process, releases on failure/exit, ignores bus renaming | PASS | `device_lease_test` |
| RealBackend lifecycle, invalid output refusal, lease-before-open, idempotent close | PASS | `real_backend_test` |
| Upstream codec and port boundary: 32-bit error, boundary ids, short frames, position expansion, saturation, open-without-send, per-motor enable, preallocated zero frame, shared-device close order, bounded read with a paused writer | PASS | upstream `runtime_io_test` |
| IMU complete-frame rule and axis order: empty/partial/truncated/trailing bytes rejected; quaternion-only pure roll/pitch/mixed match the Euler path; host stamp | PASS | YIS `imu_parse_test`, upstream `runtime_io_test` |
| Upstream dependency contract: fresh configure, no examples, no `-march=native` | PASS | upstream `dependency_contract_test` |
| Maintenance dry-run, raw error display, selected-joint load and enable through the production leased wrapper (success and refusal), can1 channel rule, per-reset baseline read-back | PASS | `maintenance_test` |
| Launcher keeps a surviving runtime across Ctrl+C/SIGTERM, reports start failure, and the default CTest registration runs the real Fake two-process pair | PASS | `launcher_test` |
| Dependency pins are mandatory from the manifest; wrong SHA/arch/commit fails configure; runtime-only configure without ONNX Runtime | PASS | `hardware_package_test` |
| Movable install tree, real + IMU + maintenance, no source/build rpath | PASS | real `cmake --install`, `mv`, `ldd` and `irmv_maintenance` dry-run from the moved prefix |
| Targeted ThreadSanitizer on the snapshot handoff | PASS | upstream `runtime_io_test` built with `-fsanitize=thread`, run under `setarch -R` |
| Full default regression | PASS | `ctest -j2`: 64/64, 28 core + 36 integration |
| Sanitizer core suite | PASS | `IRMV_SANITIZE=address,undefined`, 28/28 core |
| Runtime-only build without ONNX Runtime | PASS | `IRMV_BUILD_APPLICATION=OFF`, `ldd` has no ONNX |
| RealBackend over real DDS with scripted port | PASS | `real_backend_contract_test`: real supervisor handshake and Tracking, nonzero PD target, final zero frame, logged rejected writes, edge/far future stamps, driver error, overspeed, missing IMU |

## Bench matrix

Each row needs: prerequisites, the exact SDK/driver/YIS/vendor SHAs, the
configuration and model digest, steps, expected FSM/output, physical
observation, log and raw evidence path, and PASS/FAIL/NOT RUN.

### Before permitting Real writes

`--arm-real` only permits the host to submit drive commands; it does not verify
the physical setup. Obtain a signed per-unit configuration and verify the
independent hardware e-stop, loss-of-command behaviour and mechanical support
before the first energized test. Inspect the actual firmware/frame contract
and reconcile both sources in [`config/irmv_lower/`](../config/irmv_lower/).
Do not enable Real using the review files or a synthetic fixture.

For stop evidence, record the SDK state/output, bus capture and independently
observed drive response. Exercise hardware stop with the host unavailable;
test the software stop and process shutdown separately, including no
supervisor, a latched fault and a refused write. An exit request that leaves
the runtime commanding damping is not a stopped machine. Verify startup
rollback after partial enable and a refused zero submission; an unconfirmed
rollback is not a safe physical state.

### Recorded checks

| # | Item | Status | Required evidence |
| --- | --- | --- | --- |
| 1 | Read-only identity: every axis name/bus/id/direction/unit/offset, 32-bit errors, frequency, IMU pose/units | NOT RUN | per-axis table signed by the operator |
| 2 | Mechanical limits, hardware e-stop, firmware link-loss behaviour | NOT RUN | physical check and firmware documentation |
| 3 | Isolated single-actuator calibration, including reboot pose check; coupled mechanisms use a separate verified procedure | NOT RUN | before/after fresh feedback, config offsets, reboot observation |
| 4 | Boot, ZeroTorque, Damping on one axis then the full set; damping sign; output-side torque scaling and clamp | NOT RUN | tick log, measured torque/pose, worst send time |
| 5 | Stop sending, unplug/replug, driver error, IMU loss/recovery; Fault output on the first failing tick | NOT RUN | injected or recorded device events, output sequence |
| 6 | Standby→Damping→Initializing→Ready→Locomotion→Damping→Standby, local and external producer | NOT RUN | state log, gain continuity, physical observation |
| 7 | Software stop, application exit, supervisor timeout, Reset only to Standby/ZeroTorque, runtime restart does not resume motion | NOT RUN | logs from both processes, observed damping vs. zero output, bus capture |
| 8 | Recorder at the bench control rate for at least 10 minutes; seq/gaps and digests | NOT RUN | run index, reader output, config/model/gain digests |
| 9 | At least 30 minutes of state switching; RSS/threads/fds, control overruns, slow log consumer | NOT RUN | `/proc` samples, run logs |

## Limits of the automated evidence

- Fault-injection tests do not replace a real unplug, a real e-stop or a real
  firmware timeout.
- The host send result and `Applied` prove the host path accepted a frame, not
  that a motor applied it.
- Zero reset cannot prove firmware persistence through this protocol.
- Only x86-64 was built; no aarch64 vendor claim is made.
- The local dependency commits are not yet confirmed on the Codeup remotes.

The phase is not accepted until every required row above has a signed PASS with
evidence, and the real configuration contains only verified values.
