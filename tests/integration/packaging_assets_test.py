#!/usr/bin/env python3
"""Contract of the deployment assets installed by the robot preset.

Usage: packaging_assets_test.py <source directory>

The unit, tmpfiles and udev assets are static files; this test proves their
safety-relevant content without installing a service or touching a device.
"""

import sys
from pathlib import Path


def check(condition, message):
    if condition:
        return True
    print("FAIL: " + message)
    return False


def main() -> int:
    source = Path(sys.argv[1]).resolve()
    packaging = source / "packaging"
    unit = (packaging / "systemd/irmv-sdk.service.in").read_text(encoding="utf-8")
    tmpfiles = (packaging / "tmpfiles.d/irmv.conf").read_text(encoding="utf-8")
    rules = (packaging / "udev/99-irmv-usbcan.rules").read_text(encoding="utf-8")
    readme = (packaging / "README.md").read_text(encoding="utf-8")

    exec_start = next(
        (line for line in unit.splitlines() if line.startswith("ExecStart=")),
        "",
    )
    ok = True
    ok &= check(exec_start != "", "the unit has no ExecStart line")
    ok &= check(
        "--arm-real" not in exec_start, "the shipped unit must not arm real motion"
    )
    ok &= check(
        "--stop-all" in unit, "the unit must stop the runtime with the application"
    )
    ok &= check("User=irmv" in unit, "the unit must run as the service user")
    ok &= check(
        "ReadWritePaths=/run/lock/irmv" in unit,
        "the lease directory must stay writable",
    )
    ok &= check(
        "d /run/lock/irmv 0700 irmv irmv -" in tmpfiles,
        "tmpfiles must create the lease directory owner-only",
    )
    ok &= check('SUBSYSTEM=="usb"' in rules, "the CAN adapter rule is missing")
    ok &= check('SUBSYSTEM=="tty"' in rules, "the IMU serial rule is missing")
    ok &= check("Licensing" in readme, "the legal-review note is missing")
    if ok:
        print("packaging assets contract passed")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
