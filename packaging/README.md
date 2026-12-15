# Deployment assets

These files are installed by a `robot` preset build
(`IRMV_INSTALL_PACKAGING=ON`) and are not part of a development or simulation
install. They are ordinary files under the install prefix: installing the SDK
never writes a service manager, a device rule or a boot configuration by
itself.

| Installed path | Purpose |
| --- | --- |
| `lib/systemd/system/irmv-sdk.service` | Unit for a terminal-driven SDK session in the administrator-provisioned `/run/netns/irmv-dds` namespace. It is **not armed** for real motion and is **not a daemon**. |
| `bin/irmv` | Manual shortcuts for the Real SDK and Studio on a provisioned robot. |
| `bin/irmv-can-netns` | Check and assign PEAK PCAN-USB Pro FD channels to the robot namespace or return them to the host. |
| `lib/tmpfiles.d/irmv.conf` | Creates `/run/lock/irmv` with mode `0700` and the `irmv-sdk` service user. |
| `lib/udev/rules.d/99-irmv-usbcan.rules` | Grants the `irmv-devices` group access to the configured CAN-FD adapter and IMU USB ids. |
| `share/irmv/README.md` | This file. |

## Daily shortcuts

After the [Real motion](#real-motion) and [Live Studio](#live-studio) setup,
the robot package provides `/opt/irmv/bin/irmv`. It uses the installed SDK
account, group, device group and run configuration. Run it as your normal
user with Bash, curl, systemd and sudo available. To put it on your PATH
once, if you have no existing `irmv` shortcut, run

```sh
mkdir -p "$HOME/.local/bin"
ln -s /opt/irmv/bin/irmv "$HOME/.local/bin/irmv"
export PATH="$HOME/.local/bin:$PATH"
```

Use the stable prefix so upgrades follow the current release. Keep
`~/.local/bin` on your shell PATH for future sessions.

| Command | Effect |
| --- | --- |
| `irmv studio` | Start or reuse Studio and print its loopback URL. |
| `irmv start --arm-real` | Wait for Studio, then launch the interactive Real SDK with telemetry. |
| `irmv sdk --arm-real` | Launch only the interactive Real SDK with telemetry. |
| `irmv status` | Show both transient service states. |
| `irmv stop` | Stop the SDK, verify it is inactive, then stop Studio. Already inactive services are skipped. |

Each `--arm-real` invocation authorizes motor activation after readiness
checks. Verify the independent hardware e-stop before starting. The SDK uses
`--web --stop-all --locomotion-source none` in the provisioned `irmv-dds`
namespace. Before starting the SDK, the shortcut opens and closes an unbound
CAN RAW socket so Linux can load SocketCAN on demand. If module autoloading
is disabled, run `sudo modprobe -a can can_raw can_dev` on the host before
launching. The SDK service has no kernel module loading privileges.

Studio stays running after SDK exit. Use a second terminal for
`status` or `stop` during an interactive run. Stopping services cannot confirm
a physical stop. The shortcut can [restore CAN assignments](#automatic-can-assignment)
at SDK launch. It never enables boot units.

From a checkout, `./tools/irmv` works with an existing standard deployment
at `/opt/irmv` or a prefix selected by `IRMV_PREFIX`. For customized service
accounts use the installed command. Both forms accept absolute paths in
`IRMV_CONFIG` and `IRMV_RECORDS_ROOT` (default `/var/lib/irmv/logs`).
Match the records root to the run configuration.

Studio uses installed files by default. For temporary local testing, the
following optional absolute paths add read-only mounts only when Studio starts.
Use trusted files and restart Studio between runs to pick up changes.

- `IRMV_STUDIO_LIGHT_DIR` points to a matching `irmv_v3_fixed_neck.urdf`
  and a `meshes/` directory with the installed STL filenames.
- `IRMV_STUDIO_DEV_ROOT` points to a checkout with a compatible
  `build/robot/web_record_query` and `tools/experiment_web/live_store.py`.

## Install prefix and staging

The service unit names the **final install prefix**. It is rendered during
`cmake --install` from the prefix that invocation installs into:

* `cmake --install build/robot --prefix /opt/irmv` writes a unit whose
  `ExecStart` and `Documentation` paths are under `/opt/irmv`.
* `DESTDIR=/tmp/stage cmake --install build/robot --prefix /usr` stages the
  same `/usr` tree below `/tmp/stage`. The unit intentionally does **not**
  contain `/tmp/stage`: DESTDIR is a staging filesystem, not a deployment path.

Consequently, if an already-installed tree is copied to another absolute path,
the unit still names the old path. Reinstall into the new prefix (or edit the
unit) instead of assuming the copy rewrote it. A relative
`CMAKE_INSTALL_BINDIR`, `SYSCONFDIR` or `DATADIR` is resolved against the
install prefix above; an absolute one is used unchanged. Do not split an
ordinary launcher between a relative bindir and an absolute sysconfdir and then
stage it with a different `--prefix`: the launcher's built-in default config
path is relative to the bin directory and assumes those directories share one
prefix layout.

The unit is a systemd `ExecStart` line, so a final path containing whitespace or
`%` cannot be represented without a systemd-version-specific escape. The install
step refuses to render such a prefix; choose a prefix without those characters.

## Install

1. Create the service user, its primary group and the device group:
   `sudo groupadd --system irmv-devices`
   `sudo useradd --system --home /var/lib/irmv --shell /usr/sbin/nologin irmv-sdk`
   `sudo usermod -aG irmv-devices irmv-sdk`
2. Install the SDK into its prefix. If the prefix is not the distribution root
   (normally `/usr`), also copy the generated assets into the system paths:
   * `lib/systemd/system/irmv-sdk.service` → `/etc/systemd/system/` or
     `/usr/lib/systemd/system/`
   * `lib/tmpfiles.d/irmv.conf` → `/etc/tmpfiles.d/` or
     `/usr/lib/tmpfiles.d/`
   * `lib/udev/rules.d/99-irmv-usbcan.rules` → `/etc/udev/rules.d/` or
     `/usr/lib/udev/rules.d/`
3. Provision `etc/irmv/run.json`, `instance.json` and `model.json` from the
   signed machine configuration. The shipped prefix contains only the Fake and
   schema files.
4. Register the tmpfiles rule against the installed or copied file, for example
   `sudo systemd-tmpfiles --create /usr/lib/tmpfiles.d/irmv.conf` (or
   `/etc/tmpfiles.d/irmv.conf`). The rule creates `/run/lock/irmv` as
   `irmv-sdk:irmv-sdk`, mode `0700`; the device lease refuses a lock directory or file
   that is group- or world-writable. Do not pre-create that directory with a
   wider mode.
5. Reload the device rules with `sudo udevadm control --reload` and verify the
   ids with `udevadm info --attribute-walk` before relying on them.
6. `sudo systemctl daemon-reload` after copying the unit.
7. For manual installations, provision the isolated DDS namespace as root
   using iproute2 and systemd 242 or newer. The one-key installer does this
   automatically.

   ```sh
   sudo ip netns add irmv-dds
   sudo ip -n irmv-dds link set lo up
   test -e /run/netns/irmv-dds
   sudo ip netns exec irmv-dds ip link show
   ```

   Keep loopback as its only IP interface. Add only the dedicated CAN links below. An
   `ip netns` namespace does not survive a reboot, so re-run this
   provisioning (or do it from the host boot configuration outside this
   package) before starting the SDK. Then verify the unit parses:
   `systemd-analyze verify /usr/lib/systemd/system/irmv-sdk.service` (use the
   path the asset was copied to).

### One-key installer

`tools/install_sdk.py` automates the steps above for a Real or Sim deployment.
It pulls the pinned submodules (Real: hardware and robot description; Sim:
robot description only), verifies them, builds, stages a version directory,
preserves operator configuration, provisions the host and switches the stable
`<prefix>` symlink. `--skip-submodules` skips the update for either mode. It
also creates or updates the user shortcut
`~/.local/bin/irmv -> <prefix>/bin/irmv` unless `--link PATH` or `--no-link` is
given. It never arms Real motion.

```bash
python3 tools/install_sdk.py real --config-dir /path/to/real-config
python3 tools/install_sdk.py sim  --config-dir /path/to/sim-config
```

For `--config-dir config/irmv_lower`, put the exported ONNX at
`models/walk_261012_3k.onnx` in the source checkout before running the
installer. The installer copies the policy into `<prefix>/share/irmv/policy/`
and updates the installed `run.json` to point there. It also updates the
installed `model.json` to point to the URDF and meshes that CMake installs
from the submodule under `<prefix>/share/irmv/robot_description/`.
The source configuration is unchanged. An update without `--config-dir`
keeps the installed policy.

The packaging identity is controlled by CMake cache variables:
`IRMV_SERVICE_USER` and `IRMV_SERVICE_GROUP` default to `irmv-sdk`,
`IRMV_DEVICE_GROUP` to `irmv-devices`, `IRMV_CAN_USB_ID` to `04d8:0053` and
`IRMV_IMU_USB_ID` to `1a86:55d4`. The installer detects an existing installation
and reuses its account and USB ids unless they are given explicitly; on a new
machine it uses these defaults.

### Upgrading a previously enabled unit

Removing `[Install]` from this unit does not remove an enablement symlink that
an older install created, and it does not edit old drop-ins. Before upgrading,
check `systemctl is-enabled irmv-sdk`; disable the old unit
(`sudo systemctl disable --now irmv-sdk`) or remove the stale
`multi-user.target.wants/irmv-sdk.service` symlink, and review
`/etc/systemd/system/irmv-sdk.service.d/` for a retained `--arm-real` override.
No upgrade step in this tree changes a host service or udev state.

## Service lifecycle

The application is driven through its controlling terminal and exits when that
terminal reports EOF, when the operator presses the exit key, or when startup
fails. The unit therefore runs the SDK as a supervised terminal session on
`/dev/tty1` (`StandardInput=tty`, `TTYPath=/dev/tty1`); it is **not a daemon**.
If a getty owns that console, stop it first
(`sudo systemctl stop getty@tty1`), or override `TTYPath` in a drop-in for the
input channel this machine actually has.

The unit has no `[Install]` section, so it is not enabled at boot and
`systemctl enable` refuses it. Start it explicitly (`sudo systemctl start
irmv-sdk`). It deliberately has `Restart=no`: an automatic restart would reuse
the same `ExecStart`, and with an armed drop-in that would begin another Real
run without a fresh operator authorization. A stopped application is an
ordinary exit, not a claim that the machine is physically safe.

The unit sets `NetworkNamespacePath=/run/netns/irmv-dds`, so the runtime and
the supervising application both run in that one administrator-provisioned
Linux network namespace. `AssertPathExists=/run/netns/irmv-dds` makes a missing
namespace a start failure instead of a host-network fallback. This is the
deployment isolation, not the DDS domain or a loopback bind; see the trust
boundary below.

## Network isolation and trust boundary

The unit and the transient Real command use the same explicit namespace:
`NetworkNamespacePath=/run/netns/irmv-dds` (systemd 242 or newer). It is
provisioned by the installer or an administrator with iproute2. The only IP
interface is loopback. Dedicated physical CAN links carry raw CAN frames.
Keep Ethernet, Wi-Fi, bridges, veth pairs and NAT outside this namespace.
Provision it as shown in step 7 and
verify it before motion with `sudo ip netns exec irmv-dds ip link show` and
`test -e /run/netns/irmv-dds`. An `ip netns` namespace does not survive a
reboot, so re-provision it after every boot before starting the SDK.
`AssertPathExists=` checks only that the mount path exists, and a systemd
executor may ignore a failed `setns` for `NetworkNamespacePath=`. The launcher
therefore also receives `--require-network-namespace /run/netns/irmv-dds` and,
before spawning any child, compares `/proc/self/ns/net` with that path. It
refuses a missing, unreadable or mismatched namespace without changing any
namespace or using privilege. `PrivateNetwork=yes` is intentionally not used
because systemd may refuse to create it and it is not the deployment's
isolation control.

The deployment config must keep `"dds": {"interface": "lo", ...}` (with a
normal integer `domain`). A physical host interface name in `dds.interface`
does not exist inside the namespace, so the SDK fails at startup instead of
silently leaving the namespace. A domain number or a `lo` bind selects a DDS
bus; it does not authenticate a peer.

* **Trusted:** root or another capable administrator, and any process
  deliberately started inside `/run/netns/irmv-dds` (with
  `ip netns exec irmv-dds` or the same `NetworkNamespacePath=`). The namespace
  does not authenticate a trusted peer: an injected process that can enter the
  namespace, or an administrator who can create it, is indistinguishable from
  the intended peer at the DDS layer.
* **Outside this deployment:** other processes on the same host that are not
  in the namespace, and every remote host. They have no interface or route into
  this namespace's loopback, so network DDS discovery and data do not reach
  them. Do not bridge or publish the namespace to make a peer reachable.
* **Same UID is a separate trust boundary:** a process running as `irmv-sdk`
  outside the namespace can still read and write the same files, signal
  processes, use the same devices allowed to the group, or attach to
  shared-memory transport if the stack uses it. File modes, the dedicated
  `irmv-sdk` UID, the device lease and the udev rules protect those resources; the
  network namespace does not.
* **External target producer:** the External mode is requested at runtime with
  the application's external key, not with a startup source option. Start the
  armed transient `irmv-sdk-real.service`, then run the approved producer
  explicitly in `/run/netns/irmv-dds` (`sudo ip netns exec irmv-dds ...`, or a
  transient `systemd-run` with the same
  `NetworkNamespacePath=/run/netns/irmv-dds`) while that armed unit is running.
  The producer reads `RobotState` and publishes unarmed targets on
  `irmv/v1/external_target`; press the external key only after the application
  is `Ready` and exactly that producer is eligible. Use the same run
  configuration and DDS domain for both. A producer on the host outside the
  namespace or on another machine cannot be discovered. Do not use the shipped
  unarmed `irmv-sdk.service` for this mode.

The packaged unit does not change DDS types, topics or QoS. The supported armed
form is a transient system service created by the administrator, not a
root-owned long-lived launcher and not a `systemd-run --user` session.

## Dedicated SocketCAN interfaces

The PEAK PCAN-USB Pro FD helper runs on the host. The installer creates
`irmv-dds` and brings up `lo`. It leaves CAN ownership unchanged. After a
reboot or USB reconnect, stop the SDK and maintenance programs, secure the
robot, and check that no other process uses the buses. Moving interfaces
interrupts CAN traffic. The helper uses the standard `/run/lock/irmv`
device leases. Use that same directory for all SDK and maintenance sessions.

Use the installed configuration by default or pass the same `--config PATH`
to each command. The IDs below are examples for a five-bus deployment.
Confirm the physical assignments first. Each argument is a programmed
`peak_usb/can_channel_id` in zero-based `device_index` order. The helper
checks the USB VID/PID, adapter ID and `dev_id` channel for every configured
bus name. If Linux renumbers the devices, correct the interface naming before
trying again. Never swap the IDs just to make validation pass.

```bash
/opt/irmv/bin/irmv-can-netns inventory
sudo /opt/irmv/bin/irmv-can-netns plan --adapters FFFFFFF0 FFFFFFF1 FFFFFFF2
sudo /opt/irmv/bin/irmv-can-netns apply --adapters FFFFFFF0 FFFFFFF1 FFFFFFF2
sudo /opt/irmv/bin/irmv-can-netns check --adapters FFFFFFF0 FFFFFFF1 FFFFFFF2
sudo ip -n irmv-dds -brief link show
```

### Automatic CAN assignment

After confirming the physical mapping with `plan`, save one PEAK ID per line
in `device_index` order. For the example above, run once as the operator

```bash
dir="${XDG_CONFIG_HOME:-$HOME/.config}/irmv"
mkdir -p "$dir"
printf '%s\n' FFFFFFF0 FFFFFFF1 FFFFFFF2 > "$dir/can-adapters"
```

With this file present, `irmv start --arm-real` and `irmv sdk --arm-real`
run the installed `irmv-can-netns apply` with the selected run configuration
before launching the Real SDK. The namespace must already exist with loopback
up. A failed check or transfer blocks SDK launch. Already assigned channels
stay in place. Use only dedicated buses, since moving a host interface
interrupts traffic. Reconnect USB devices between runs. This check runs at
launch only. Studio, status and stop never move interfaces. Remove the file to
return to manual assignment.

To inspect the assigned buses while the SDK runs, use the passive health check.

```bash
sudo ip netns exec irmv-dds /opt/irmv/bin/irmv-can-netns health
```

It listens for ACK and BUS-OFF error frames for three seconds and prints
SocketCAN controller states and available error counters. It sends no probes
and leaves controller settings unchanged. Adapter support and existing error
reporting settings determine which events are visible. A silent receive-only
bus may report no errors even when no motor is powered. Use the launcher's
per-bus feedback counts and logged motor receive timestamps alongside this
snapshot.

For this example, `can0`–`can4` move into `irmv-dds` and `can5` stays on
the host. Repeating `apply` leaves assigned links alone. Moved interfaces
are down until the driver configures them. The helper sends no motor
commands. It attempts to reverse completed moves on failure. Inspect both
namespaces if a transfer is interrupted. No automatic reattachment or
arming occurs. Check the assignment before each Real session.

Run maintenance inside the same namespace while the SDK is stopped.
The current driver configures CAN timing and brings links up on every open,
including diagnostics, so use transient network administration privileges.

```bash
sudo systemd-run --wait --pipe --collect --uid=irmv-sdk --gid=irmv-sdk \
  -p SupplementaryGroups=irmv-devices \
  -p NetworkNamespacePath=/run/netns/irmv-dds \
  -p AmbientCapabilities=CAP_NET_ADMIN -p CapabilityBoundingSet=CAP_NET_ADMIN \
  /opt/irmv/bin/irmv_maintenance --config /opt/irmv/etc/irmv/run.json \
  heartbeat-decode --duration-ms 3000 --rate-hz 5
```

To return the configured channels to the host, first stop all bus users.
Use the same configuration and IDs as for assignment, before changing
deployments. Returned interfaces stay down.

```bash
sudo /opt/irmv/bin/irmv-can-netns release --adapters FFFFFFF0 FFFFFFF1 FFFFFFF2
```

## Real motion

For SocketCAN, complete the assignment and read-only check above first.
The installed launcher checks that the namespace contains exactly the
configured physical CAN interfaces and active loopback, with DDS on `lo`.
The transient capability below allows the pinned driver to configure those
interfaces. Studio stays on the host without device or network privileges.

The unit deliberately omits `--arm-real`. That flag is the operator's per-run
authorization and must not be baked into a unit that starts on boot or into a
persistent `ExecStart` drop-in: a retained flag authorizes every later start
without a new decision. For Real motion, use a transient systemd service that
applies the same namespace and runs as the dedicated `irmv-sdk` UID. This is a
manual per-run authorization; do not add `--arm-real` to the shipped unit or to
a drop-in. Replace the example prefix `/opt/irmv` with the installed prefix:

```sh
sudo systemd-run --unit=irmv-sdk-real --pty --wait --collect \
  --uid=irmv-sdk --gid=irmv-sdk \
  --property=SupplementaryGroups=irmv-devices \
  --property=AmbientCapabilities=CAP_NET_ADMIN \
  --property=CapabilityBoundingSet=CAP_NET_ADMIN \
  --property=NetworkNamespacePath=/run/netns/irmv-dds \
  --property=AssertPathExists=/run/netns/irmv-dds \
  --property=PrivateTmp=yes \
  --property=NoNewPrivileges=yes \
  --property=ProtectHome=yes \
  --property=ProtectSystem=full \
  --property=StateDirectory=irmv \
  --property=ReadWritePaths=/run/lock/irmv \
  --property=WorkingDirectory=/var/lib/irmv \
  --property=TimeoutStopSec=30 \
  /opt/irmv/bin/irmv-sdk --arm-real \
  --config /opt/irmv/etc/irmv/run.json --stop-all \
  --require-network-namespace /run/netns/irmv-dds
```

This command does not modify the shipped unit or create a drop-in. Do not run
`irmv-sdk --arm-real` directly on the host network; there is no supported
unisolated armed path. `systemd-run` is invoked with the administrator's
privilege to attach the transient service to the provisioned namespace, but
the service -- launcher, runtime and application -- runs as `irmv-sdk`; no root SDK
launcher process remains. The launcher's
`--require-network-namespace /run/netns/irmv-dds` re-checks the inherited
namespace before starting any child, so an executor that ignored a failed
`setns` cannot start the Real run on the host network. `--pty` attaches the
service to this terminal so the application's configured exit key works. A
terminal EOF or disconnect at the systemd-run client stops only the pty
forwarding; it does not by itself stop the armed transient service, which can
keep running. Check `systemctl status irmv-sdk-real.service`. Use the
configured exit key, or recover with a separate
`sudo systemctl stop irmv-sdk-real.service`. That stop is a host request, not
proof of physical stop. `--wait` keeps systemd-run attached until the service
ends, `--property=TimeoutStopSec=30` matches the shipped unit, and `--collect`
removes the transient unit after exit. The unit is not enabled and does not
survive the run.

The transient service does not inherit the administrator's shell environment.
Use the launcher's install defaults and the `/var/lib/irmv` working directory
(the runtime log is written below it), and pass a deployment-specific setting
explicitly, for example `-E IRMV_LOCK_DIR=/run/lock/irmv`. Ensure a custom lock
directory is also used by `irmv_maintenance` and is provisioned for `irmv-sdk`. The
launcher ignores an ambient `IRMV_WEB_TELEMETRY_SOCKET`. To watch live,
append `--web` to the SDK arguments above and run Studio separately on
the host as described below. Do not add host networking or publish a
port from the DDS namespace.

`--stop-all` stops the runtime after the application exits; it is a host
request, not proof of physical motion. An accepted host write is never proof of
physical motion.

## Live Studio

Start Studio on the robot host, **outside** `irmv-dds`. For Real,
`irmv-sdk --web` enables the recorder's live output to
`/run/irmv-telemetry/live.sock`; it does not start Studio or print an SDK
loopback URL. Enable `telemetry.recorder.enabled` in the run configuration.

Create the separate Studio user once (use your SDK's primary group in place
of `irmv-sdk` if customized). Do not add this user to the device group.
On a fresh machine, provision the SDK working directory and recording root
before starting Studio (adjust `/var/lib/irmv/logs` for a custom recorder):

```sh
sudo useradd --system --gid irmv-sdk --no-create-home --shell /usr/sbin/nologin irmv-studio
sudo install -d -m 0750 -o irmv-sdk -g irmv-sdk /var/lib/irmv /var/lib/irmv/logs
```

Start the independent Studio service (adjust the prefix, config, and records
root to match the SDK). Use `telemetry.recorder.directory` for `--records-root`,
falling back to `telemetry.directory` if the recorder directory is `null`.
Relative paths are interpreted from `/var/lib/irmv` in both services. The SDK
group needs traverse/read access to the recordings;
keep the recorder's standard file modes or grant group read access if the
deployment uses stricter modes.

```sh
sudo systemd-run --unit=irmv-studio --collect \
  --uid=irmv-studio --gid=irmv-sdk \
  --property=WorkingDirectory=/var/lib/irmv \
  --property=RuntimeDirectory=irmv-telemetry \
  --property=RuntimeDirectoryMode=0750 \
  --property=StateDirectory=irmv-studio \
  --property=StateDirectoryMode=0700 \
  --property=UMask=0077 \
  --property=PrivateDevices=yes \
  --property=NoNewPrivileges=yes \
  --property=ProtectSystem=strict \
  --property=ProtectHome=yes \
  /opt/irmv/bin/irmv_experiment_web --robot \
  --config /opt/irmv/etc/irmv/run.json \
  --records-root /var/lib/irmv/logs --data-dir /var/lib/irmv-studio
```

Studio reports its URL in `journalctl -u irmv-studio`. Open
`http://127.0.0.1:8765/` on the robot host. From an operator machine, run
`ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 <robot-host>` and open the same
URL there. No DDS traffic is forwarded. Studio can stop or restart
independently; live updates are best-effort and committed recording continues.

## Licensing

This repository has no distribution license file and the vendor CAN/IMU
libraries have their own terms. Do not redistribute a package until the
license and notice review for the vendor binaries is complete.
