"""Idempotent host provisioning for a Real SDK installation."""

from __future__ import annotations

import re
import shutil
import tempfile
from dataclasses import dataclass
from pathlib import Path

from .layout import LayoutError, parse_usb_id
from .runner import Runner

DEFAULT_SERVICE_USER = "irmv-sdk"
DEFAULT_SERVICE_GROUP = "irmv-sdk"
DEFAULT_DEVICE_GROUP = "irmv-devices"
DEFAULT_CAN_USB_ID = "04d8:0053"
DEFAULT_IMU_USB_ID = "1a86:55d4"
CAN_USB_CANDIDATES = ("04d8:0053", "2e88:4603", "0c72:0011")

UNIT_NAME = "irmv-sdk.service"
REAL_UNIT_NAME = "irmv-sdk-real.service"
NAMESPACE = "irmv-dds"
NAMESPACE_PATH = Path("/run/netns") / NAMESPACE

NETNS_UNIT = """[Unit]
Description=IRMV DDS loopback network namespace
After=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/bin/sh -c 'ip netns add irmv-dds 2>/dev/null || true; ip -n irmv-dds link set lo up'

[Install]
WantedBy=multi-user.target
"""


@dataclass(frozen=True)
class Identity:
    service_user: str
    service_group: str
    device_group: str
    can_usb_id: str | None = None
    imu_usb_id: str | None = None


def _read(path: Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8")
    except OSError:
        return None


def _first_unit_value(text: str | None, key: str) -> str | None:
    if not text:
        return None
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith(key + "="):
            value = stripped.split("=", 1)[1].strip()
            return value or None
    return None


def _udev_values(text: str | None) -> tuple[str | None, str | None, str | None]:
    if not text:
        return None, None, None
    group = None
    can_id = None
    imu_id = None
    for line in text.splitlines():
        if line.lstrip().startswith("#"):
            continue
        if "GROUP=" in line:
            group = line.split("GROUP=", 1)[1].split(",", 1)[0].strip().strip('"')
        if 'SUBSYSTEM=="usb"' in line:
            match = re.search(
                r'ATTR\{idVendor\}=="([0-9a-fA-F]{4})".*'
                r'ATTR\{idProduct\}=="([0-9a-fA-F]{4})"',
                line,
            )
            if match:
                can_id = f"{match.group(1)}:{match.group(2)}".lower()
        if 'SUBSYSTEM=="tty"' in line:
            match = re.search(
                r'ATTRS\{idVendor\}=="([0-9a-fA-F]{4})".*'
                r'ATTRS\{idProduct\}=="([0-9a-fA-F]{4})"',
                line,
            )
            if match:
                imu_id = f"{match.group(1)}:{match.group(2)}".lower()
    return group, can_id, imu_id


def detect_identity(prefix: Path) -> tuple[Identity, bool]:
    """Read the identity of an existing install, if one is present."""
    unit_candidates = [
        Path("/etc/systemd/system") / UNIT_NAME,
        prefix / "lib/systemd/system" / UNIT_NAME,
    ]
    unit_text = None
    for path in unit_candidates:
        unit_text = _read(path)
        if unit_text:
            break
    user = _first_unit_value(unit_text, "User")
    group = _first_unit_value(unit_text, "Group")

    rule_candidates = [
        Path("/etc/udev/rules.d/99-irmv-usbcan.rules"),
        prefix / "lib/udev/rules.d/99-irmv-usbcan.rules",
    ]
    rule_text = None
    for path in rule_candidates:
        rule_text = _read(path)
        if rule_text:
            break
    device_group, can_id, imu_id = _udev_values(rule_text)

    existing = any(value is not None for value in (user, group, device_group))
    return (
        Identity(
            service_user=user or DEFAULT_SERVICE_USER,
            service_group=group or DEFAULT_SERVICE_GROUP,
            device_group=device_group or DEFAULT_DEVICE_GROUP,
            can_usb_id=can_id,
            imu_usb_id=imu_id,
        ),
        existing,
    )


def resolve_identity(
    detected: Identity,
    *,
    service_user: str | None,
    service_group: str | None,
    device_group: str | None,
    can_usb_id: str | None,
    imu_usb_id: str | None,
) -> Identity:
    can = can_usb_id or detected.can_usb_id
    imu = imu_usb_id or detected.imu_usb_id
    if can is not None:
        parse_usb_id(can)
    if imu is not None:
        parse_usb_id(imu)
    return Identity(
        service_user=service_user or detected.service_user,
        service_group=service_group or detected.service_group,
        device_group=device_group or detected.device_group,
        can_usb_id=can,
        imu_usb_id=imu,
    )


def detect_attached_usb(identity: Identity, runner: Runner) -> Identity:
    if identity.can_usb_id and identity.imu_usb_id:
        return identity
    listing = runner.run(["lsusb"], capture=True, check=False)
    present = set(
        match.lower()
        for match in re.findall(
            r"\bID ([0-9a-fA-F]{4}:[0-9a-fA-F]{4})\b", listing.stdout
        )
    )
    can = identity.can_usb_id
    if can is None:
        matches = [item for item in CAN_USB_CANDIDATES if item in present]
        if len(matches) > 1:
            raise LayoutError(
                "more than one CAN-FD candidate is attached; pass --can-usb-id"
            )
        if len(matches) == 1:
            can = matches[0]
        else:
            print(
                "warning: no CAN-FD adapter detected; using the default "
                f"{DEFAULT_CAN_USB_ID} for the udev rule"
            )
            can = DEFAULT_CAN_USB_ID
    imu = identity.imu_usb_id
    if imu is None:
        if DEFAULT_IMU_USB_ID in present:
            imu = DEFAULT_IMU_USB_ID
        else:
            print(
                "warning: no IMU serial interface detected; using the default "
                f"{DEFAULT_IMU_USB_ID} for the udev rule"
            )
            imu = DEFAULT_IMU_USB_ID
    return Identity(
        identity.service_user,
        identity.service_group,
        identity.device_group,
        can,
        imu,
    )


def _install_text(runner: Runner, text: str, destination: Path) -> None:
    with tempfile.NamedTemporaryFile("w", delete=False, encoding="utf-8") as stream:
        stream.write(text)
        temporary = Path(stream.name)
    try:
        runner.run(
            ["install", "-D", "-m", "0644", str(temporary), str(destination)],
            sudo=True,
        )
    finally:
        temporary.unlink(missing_ok=True)


def _install_file(runner: Runner, source: Path, destination: Path) -> None:
    runner.run(
        ["install", "-D", "-m", "0644", str(source), str(destination)],
        sudo=True,
    )


def active_units(runner: Runner) -> list[str]:
    if runner.dry_run:
        return []
    active: list[str] = []
    for unit in (UNIT_NAME, REAL_UNIT_NAME):
        result = runner.run(
            ["systemctl", "is-active", "--quiet", unit], check=False, capture=True
        )
        if result.returncode == 0:
            active.append(unit)
    return active


def ensure_accounts(runner: Runner, identity: Identity) -> None:
    for group in (identity.service_group, identity.device_group):
        if (
            runner.run(["getent", "group", group], check=False, capture=True).returncode
            != 0
        ):
            runner.run(["groupadd", "--system", group], sudo=True)
    if (
        runner.run(
            ["getent", "passwd", identity.service_user], check=False, capture=True
        ).returncode
        != 0
    ):
        runner.run(
            [
                "useradd",
                "--system",
                "--gid",
                identity.service_group,
                "--home",
                "/var/lib/irmv",
                "--shell",
                "/usr/sbin/nologin",
                identity.service_user,
            ],
            sudo=True,
        )
    runner.run(
        ["usermod", "-aG", identity.device_group, identity.service_user], sudo=True
    )


def ensure_namespace(runner: Runner, boot_unit: bool) -> None:
    if not NAMESPACE_PATH.exists():
        runner.run(["ip", "netns", "add", NAMESPACE], sudo=True)
    runner.run(["ip", "-n", NAMESPACE, "link", "set", "lo", "up"], sudo=True)
    if boot_unit:
        _install_text(
            runner,
            NETNS_UNIT,
            Path("/etc/systemd/system/irmv-dds-netns.service"),
        )
        runner.run(
            ["systemctl", "enable", "--now", "irmv-dds-netns.service"], sudo=True
        )


def provision(
    runner: Runner,
    version_dir: Path,
    identity: Identity,
    *,
    boot_namespace: bool = True,
    migrate_user: bool = False,
) -> None:
    active = active_units(runner)
    if active:
        raise LayoutError(
            "refusing to update while an SDK unit is active: "
            + ", ".join(active)
            + "; stop it explicitly after confirming the robot is safe"
        )
    ensure_accounts(runner, identity)
    _install_file(
        runner,
        version_dir / "lib/systemd/system" / UNIT_NAME,
        Path("/etc/systemd/system") / UNIT_NAME,
    )
    _install_file(
        runner,
        version_dir / "lib/tmpfiles.d/irmv.conf",
        Path("/etc/tmpfiles.d/irmv.conf"),
    )
    _install_file(
        runner,
        version_dir / "lib/udev/rules.d/99-irmv-usbcan.rules",
        Path("/etc/udev/rules.d/99-irmv-usbcan.rules"),
    )
    ensure_namespace(runner, boot_namespace)
    runner.run(["systemctl", "daemon-reload"], sudo=True)
    runner.run(["systemd-tmpfiles", "--create", "/etc/tmpfiles.d/irmv.conf"], sudo=True)
    runner.run(["udevadm", "control", "--reload"], sudo=True)
    if shutil.which("udevadm"):
        runner.run(
            [
                "udevadm",
                "verify",
                "/etc/udev/rules.d/99-irmv-usbcan.rules",
            ],
            check=False,
            capture=True,
        )
    if migrate_user:
        runner.run(
            [
                "chown",
                "-R",
                f"{identity.service_user}:{identity.service_group}",
                "/var/lib/irmv",
            ],
            sudo=True,
        )
