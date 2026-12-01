# Deployment assets

These files are installed by a `robot` preset build
(`IRMV_INSTALL_PACKAGING=ON`) and are not part of a development or simulation
install.

| Installed path | Purpose |
| --- | --- |
| `lib/systemd/system/irmv-sdk.service` | Service unit for the two SDK processes. It is **not armed** for real motion. |
| `lib/tmpfiles.d/irmv.conf` | Creates `/run/lock/irmv` with mode `0700` and the `irmv` service user. |
| `lib/udev/rules.d/99-irmv-usbcan.rules` | Grants the `irmv` group access to the pinned CAN-FD adapter and IMU USB ids. |

## Install

1. Create the service user and group:
   `sudo useradd --system --home /var/lib/irmv --shell /usr/sbin/nologin irmv`
2. Install the SDK into its prefix, then copy the generated unit and rules
   into `/etc/systemd/system` and `/etc/udev/rules.d` if the prefix is not the
   distribution root, or use `cmake --install` with the distribution prefix.
3. Provision `etc/irmv/run.json`, `instance.json` and `model.json` from the
   signed machine configuration. The shipped prefix contains only the Fake and
   schema files.
4. Run `sudo systemd-tmpfiles --create` and `sudo udevadm control --reload`.
5. Verify the device ids with `udevadm info --attribute-walk` before relying on
   the rules.

## Real motion

The unit deliberately omits `--arm-real`. That flag is the operator's
per-run authorization and must not be baked into a unit that starts on boot.
Use a drop-in that replaces `ExecStart` for a supervised run, or start the
approved bench command directly. An accepted host write is never proof of
physical motion.

## Licensing

This repository has no distribution license file and the vendor CAN/IMU
libraries have their own terms. Do not redistribute a package until the
license and notice review for the vendor binaries is complete.
