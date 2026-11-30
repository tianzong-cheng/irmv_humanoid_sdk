# Hardware migration provenance

This document records where every hardware fact of the real backend comes from,
and which facts are still unverified. It is not a machine configuration: the
shipped `config/fake/run.json` stays fake, and the synthetic fixture in
`tests/support/hardware/real_two_joint.json` contains test values only.

## Baselines

| Item | Value | Source |
| --- | --- | --- |
| SDK baseline | `main@425290f58735cd0deb16585dc1c9f28f4c1b66f6` | plan baseline |
| IRMVControl upstream | `6bc7ed0` before this branch | `/home/tianzong/Workspace/Humanoid/IRMVControl` |
| IRMVControl with runtime I/O | `0f161dbeeb1837497a00e119b08e996b03a21074` | this branch, `deps/irmv_control` |
| YIS IMU driver | `4dda95fddbaee3756c15a22924d3e4058fa883c8` | this branch, `deps/yis_imu_driver` |
| Vendor library | `libcontrolcanfd.so`, SHA-256 `56beee8e...f0b2c`, ELF x86-64 (machine 62) | `deps/irmv_control/ThirdParty/controlcanfd/libs` |
| Licence | IRMVControl ships the repository `LICENSE`; YIS ships `LICENSE` | each checkout |

Publishing the two commits to the Codeup remotes and recording the returned
remote SHAs is a delivery step that needs credentials. The local pins are what
this branch was built and tested against; they are not proof that the remote
branches contain the commits. `tools/verify_hardware_dependencies.py` checks the
local pins, the submodule URLs and the vendor digest/architecture.

## Legacy reference

The only read-only reference is `/home/tianzong/Workspace/Humanoid/irmv_humanoid_v3_sdk`.
The old driver's five bench programs were mapped to the one maintenance program;
they are not copied into the build.

## The twelve axes (candidate wiring, to be confirmed on the bench)

This table captures the historical migration candidates from a two-bus
deployment. The current legacy checkout differs in ankle IDs, ankle torque
constants, left ankle roll direction and the adapter interface. Compare both sources in
[`config/irmv_lower/`](../config/irmv_lower/); neither source replaces physical
verification on the target machine.

| Joint | Bus | `(bus, motor_id)` | Legacy direction | Reduction | Offset | Kt | Limits |
| --- | --- | --- | --- | --- | --- | --- | --- |
| left_hip_pitch | can0 (channel 0) | can0, 1 | +1 | unverified | 0 | 2.2 (legacy global) | unverified |
| left_hip_roll | can0 | can0, 2 | +1 | unverified | 0 | 2.2 | unverified |
| left_hip_yaw | can0 | can0, 3 | -1 | unverified | 0 | 2.2 | unverified |
| left_knee | can0 | can0, 4 | +1 | unverified | 0 | 2.2 | unverified |
| left_ankle_pitch | can0 | can0, 16 | -1 | unverified | 0 | 2.2 | unverified |
| left_ankle_roll | can0 | can0, 17 | +1 | unverified | 0 | 2.2 | unverified |
| right_hip_pitch | can1 (channel 1) | can1, 7 | -1 | unverified | 0 | 2.2 | unverified |
| right_hip_roll | can1 | can1, 8 | +1 | unverified | 0 | 2.2 | unverified |
| right_hip_yaw | can1 | can1, 9 | -1 | unverified | 0 | 2.2 | unverified |
| right_knee | can1 | can1, 10 | -1 | unverified | 0 | 2.2 | unverified |
| right_ankle_pitch | can1 | can1, 18 | -1 | unverified | 0 | 2.2 | unverified |
| right_ankle_roll | can1 | can1, 19 | -1 | unverified | 0 | 2.2 | unverified |

Bus options: vendor device type 41 (`USBCANFD_200U`), device index 0,
arbitration 1 Mbit/s, data 5 Mbit/s, ISO CAN-FD on, termination off. These
are historical adapter candidates. The current legacy source uses Linux
SocketCAN and does not establish vendor device index, ISO mode or termination.
Verify the actual target adapter.

Legacy motor strings (`MG6012E-i36`, `M10015E-i10`) are observations, not a
source of numeric ratios: the legacy code used `1/22.64` as the driver's default
output gear and passed `+1` or `-1` as each motor's `MotorConfiguration.gear`
(four axes `+1`, eight axes `-1`; the sign was the old direction convention, and
there was no separate direction field). It never encoded the model ratio per
joint. The adapter now applies one motor/joint ratio from the configuration and
never a second internal ratio.

## Protocol and units

The heartbeat frame `0x7NN` (11 bytes minimum) is decoded as:

| Bytes | Field | Conversion |
| --- | --- | --- |
| 0..3 | error code | kept as the complete `uint32_t`; unknown bits are reported raw |
| 4..5 | position, int16 | `/65536 * 2π` rad, single loop, expanded to multi-turn |
| 6..7 | speed, int16 | `/65536 * 2π * 1000` rad/s, rotor side |
| 8..9 | current, int16 | `* 3.3 / 0.002 / 65536 / 20` A |
| 10 | mode | reported, not interpreted |

The control frame is `0x400`, 64 bytes; byte 0 is the mode, and motor `N` at
bytes `1 + (N-1)*2`. The torque encoding is the legacy current scale
`tau / Kt / 3.3 * 0.002 * 65536 * 20`, clamped to `int16`. Verify `Kt` per
installed motor; values in legacy source are not calibration evidence.
The pinned `RuntimeIo` submits enable as `id=motor_id` with `data[0]=0x01`.
The SDK also uses `id=motor_id` for disable/reset (`0x00`/`0xFF`). Earlier
migration notes listed `0x300` for enable. The pinned behaviour is not changed
on the strength of that note: reconcile the discrepancy against the actual
firmware specification and on-bus evidence before allowing Real writes.

`RuntimeIo::Open` opens devices and starts reception only. The explicit Real
arming sequence and rollback are described in
[Hardware configuration](hardware-config.md#device-ownership). The read-only
maintenance diagnostic transmits nothing. The vendor send call is synchronous
and has no documented worst-case bound; the bench item must measure it before a
control-period claim is accepted.

## Missing facts and gates

These are required before a real configuration can be written, and they block
the corresponding bench item:

- per-joint reduction ratio and sign, verified from raw frames and motion;
- per-joint torque constant and encoder offset;
- firmware link-loss timeout and required command rate;
- hardware emergency-stop behaviour and its effect on the bus;
- zero-point persistence evidence after a reboot (the protocol has no
  independent read-back acknowledgement);
- vendor library distribution permission for the deployed machines;
- an aarch64 vendor library: only x86-64 was available, so no aarch64 claim is
  made.

No guessed value is written into a runnable real configuration. The hardware
configuration schema, however, is exercised by synthetic fixtures.
