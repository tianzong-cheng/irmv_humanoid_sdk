#!/usr/bin/python3 -I
"""Assign explicitly identified PEAK channels to the isolated IRMV namespace."""

import argparse
import fcntl
import json
import os
import pwd
import re
import stat
import subprocess
import sys
from contextlib import ExitStack
from pathlib import Path

NS = "irmv-dds"
IP = "/usr/sbin/ip"
LOCK_DIR = Path("/run/lock/irmv")
SERVICE_USER = "@IRMV_SERVICE_USER@"
DEFAULT_CONFIG = Path(__file__).resolve().parent / "@IRMV_LAUNCH_CONFIG@"


def inventory(root=Path("/sys/class/net")):
    """Read in the target network namespace with its own sysfs mount."""
    links = {}
    for link in root.iterdir():
        kind = (link / "type").read_text().strip()
        identity = None
        if kind == "280" and (link / "peak_usb/can_channel_id").is_file():
            usb = (link / "device").resolve().parent
            if (
                (usb / "idVendor").read_text().strip() == "0c72"
                and (usb / "idProduct").read_text().strip() == "0011"
            ):
                adapter = (link / "peak_usb/can_channel_id").read_text().strip()
                identity = [adapter.upper(), int((link / "dev_id").read_text(), 0)]
        links[link.name] = {
            "id": identity,
            "up": bool(int((link / "flags").read_text(), 0) & 1),
            "type": kind,
        }
    return links


def assignments(config, adapters):
    run = json.loads(config.read_text())
    instance_path = config.parent / run["robot_instance"]
    instance = json.loads(instance_path.read_text())
    model = json.loads((instance_path.parent / instance["robot_model"]).read_text())
    if instance["backend"] != "real" or run["dds"]["interface"] != "lo":
        raise ValueError("expected a Real deployment with DDS on lo")
    if len(set(adapters)) != len(adapters) or any(
        not re.fullmatch("[0-9A-F]{8}", value) or value == "FFFFFFFF"
        for value in adapters
    ):
        raise ValueError("supply unique programmed 8-digit PEAK adapter IDs")
    expected = {}
    locks = set()
    buses = instance["buses"]
    for bus in model["buses"]:
        name, device_type = bus["name"], bus["device_type"]
        if not re.fullmatch(r"can[0-9]{1,12}", name) or name in expected:
            raise ValueError(f"invalid or duplicate SocketCAN interface {name!r}")
        index = buses[name]["device_index"]
        channel = buses[name]["channel"]
        if (
            type(index) is not int
            or not 0 <= index < len(adapters)
            or type(channel) is not int
            or channel not in (0, 1)
            or type(device_type) is not int
            or not 0 <= device_type <= 0xFFFFFFFF
        ):
            raise ValueError(f"invalid adapter binding for {name}")
        identity = [adapters[index], channel]
        if identity in expected.values():
            raise ValueError(f"duplicate physical channel for {name}")
        expected[name] = identity
        locks.add(f"can-{device_type}-{index}.lock")
    if not expected or set(expected) != set(buses):
        raise ValueError("model and instance must specify the same nonempty bus set")
    return expected, sorted(locks)


def target_inventory():
    # ip netns exec remounts sysfs for the target. A plain setns can still
    # expose the caller's /sys/class/net.
    output = subprocess.check_output(
        [
            IP,
            "netns",
            "exec",
            NS,
            sys.executable,
            "-I",
            str(Path(__file__).resolve()),
            "inventory",
        ],
        text=True,
    )
    return json.loads(output)


def plan(expected, host, target, release=False):
    lo = target.get("lo", {})
    if lo.get("type") != "772" or not lo.get("up"):
        raise ValueError(f"{NS} needs an active loopback")
    extra = set(target) - {"lo"} - set(expected)
    if extra:
        raise ValueError(f"unexpected interfaces in {NS}: {sorted(extra)}")
    moves = []
    for name, identity in expected.items():
        inside = name in target
        current = (target if inside else host).get(name)
        if current is None or current["id"] != identity:
            raise ValueError(f"{name}: expected PEAK {identity}, found {current}")
        matches = sum(
            link["id"] == identity
            for links in (host, target)
            for link in links.values()
        )
        if matches != 1:
            raise ValueError(f"{name}: ambiguous physical channel {identity}")
        if inside == release:
            if release and name in host:
                raise ValueError(f"host already has {name}")
            moves.append(name)
    return moves


def acquire_locks(stack, names, uid, directory=LOCK_DIR):
    # Share the C++ DeviceLease names and nonblocking flock protocol.
    fd = os.open(directory, os.O_DIRECTORY | os.O_NOFOLLOW | os.O_RDONLY)
    stack.callback(os.close, fd)
    info = os.fstat(fd)
    if info.st_uid != uid or info.st_mode & 0o022:
        raise ValueError(f"unsafe SDK lock directory {directory}")
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    for name in names:
        flags = os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK
        try:
            lock = os.open(name, flags | os.O_CREAT | os.O_EXCL, 0o600, dir_fd=fd)
        except FileExistsError:
            lock = os.open(name, flags, dir_fd=fd)
            stack.callback(os.close, lock)
        else:
            stack.callback(os.close, lock)
            os.fchown(lock, uid, info.st_gid)
        item = os.fstat(lock)
        if (
            not stat.S_ISREG(item.st_mode)
            or item.st_nlink != 1
            or item.st_uid != uid
            or item.st_mode & 0o022
        ):
            raise ValueError(f"unsafe device lock {name}")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError(f"device in use: {name}") from exc


def move(name, release):
    prefix = [IP, "-n", NS] if release else [IP]
    command = [*prefix, "link", "set", "dev", name]
    subprocess.run([*command, "down"], check=True)
    subprocess.run([*command, "netns", "1" if release else NS], check=True)


def transfer(expected, release):
    pending = plan(expected, inventory(), target_inventory(), release)
    moved = []
    try:
        for name in pending:
            # Detect unplug or re-enumeration between individual moves.
            if name not in plan(expected, inventory(), target_inventory(), release):
                raise ValueError(f"{name} changed during assignment")
            move(name, release)
            moved.append(name)
        if plan(expected, inventory(), target_inventory(), release):
            raise ValueError("incomplete transfer")
    except BaseException:
        for name in reversed(moved):
            try:
                source = inventory() if release else target_inventory()
                if source[name]["id"] != expected[name]:
                    raise ValueError("identity changed")
                move(name, not release)
            except (KeyError, OSError, ValueError, subprocess.SubprocessError) as exc:
                print(f"rollback failed for {name}: {exc}", file=sys.stderr)
        print("Inspect both namespaces. Touched links may be down.", file=sys.stderr)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action", choices=("inventory", "plan", "apply", "check", "release")
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument(
        "--adapters",
        nargs="+",
        type=str.upper,
        help="PEAK IDs in instance device_index order",
    )
    args = parser.parse_args()
    if args.action == "inventory":
        print(json.dumps(inventory(), indent=2))
        return
    if not args.adapters:
        parser.error("--adapters is required")
    expected, locks = assignments(args.config.resolve(), args.adapters)
    if not os.path.samefile("/proc/self/ns/net", "/proc/1/ns/net") or os.path.samefile(
        "/proc/self/ns/net", f"/run/netns/{NS}"
    ):
        raise ValueError("run on the host with a separate irmv-dds namespace")
    if args.action in ("plan", "check"):
        pending = plan(expected, inventory(), target_inventory())
        for name, (adapter, channel) in expected.items():
            print(f"{name} {adapter}/{channel}: {'host' if name in pending else NS}")
        if args.action == "check" and pending:
            raise ValueError(f"missing from {NS}: {pending}")
        return
    with ExitStack() as stack:
        acquire_locks(stack, locks, pwd.getpwnam(SERVICE_USER).pw_uid)
        transfer(expected, args.action == "release")
    destination = "host" if args.action == "release" else NS
    print("Verified", ", ".join(expected), "in", destination)


if __name__ == "__main__":
    try:
        main()
    except (KeyError, TypeError, OSError, ValueError, subprocess.SubprocessError) as error:
        sys.exit(f"irmv-can-netns: {error}")
