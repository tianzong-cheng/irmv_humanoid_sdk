# Deployment assets

These files are installed by a `robot` preset build
(`IRMV_INSTALL_PACKAGING=ON`) and are not part of a development or simulation
install. They are ordinary files under the install prefix: installing the SDK
never writes a service manager, a device rule or a boot configuration by
itself.

| Installed path | Purpose |
| --- | --- |
| `lib/systemd/system/irmv-sdk.service` | Unit for a terminal-driven SDK session. It is **not armed** for real motion and is **not a daemon**. |
| `lib/tmpfiles.d/irmv.conf` | Creates `/run/lock/irmv` with mode `0700` and the `irmv` service user. |
| `lib/udev/rules.d/99-irmv-usbcan.rules` | Grants the `irmv` group access to the pinned CAN-FD adapter and IMU USB ids. |
| `share/irmv/README.md` | This file. |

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

1. Create the service user and group:
   `sudo useradd --system --home /var/lib/irmv --shell /usr/sbin/nologin irmv`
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
   `irmv:irmv`, mode `0700`; the device lease refuses a lock directory or file
   that is group- or world-writable. Do not pre-create that directory with a
   wider mode.
5. Reload the device rules with `sudo udevadm control --reload` and verify the
   ids with `udevadm info --attribute-walk` before relying on them.
6. `sudo systemctl daemon-reload` after copying the unit.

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

## Real motion

The unit deliberately omits `--arm-real`. That flag is the operator's per-run
authorization and must not be baked into a unit that starts on boot or into a
persistent `ExecStart` drop-in: a retained flag authorizes every later start
without a new decision. For Real motion, start an explicitly authorized
supervised command directly (for example `irmv-sdk --arm-real --config ...`
from the operator's terminal session), or use the approved bench command.
`--stop-all` stops the runtime after the application exits; it is a host
request, not proof of physical motion. An accepted host write is never proof of
physical motion.

## Licensing

This repository has no distribution license file and the vendor CAN/IMU
libraries have their own terms. Do not redistribute a package until the
license and notice review for the vendor binaries is complete.
