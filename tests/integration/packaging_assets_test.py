#!/usr/bin/env python3
"""Contract of the deployment assets installed by the robot preset.

Usage: packaging_assets_test.py <source directory> [options]

Without extra options the test renders the service unit with
packaging/render_unit.cmake for synthetic prefixes and inspects the static
tmpfiles, udev and documentation assets. With --installed-prefix it also
inspects the final installed files, which is what a release staging step should
do: the unit must name the prefix that was actually installed, not the prefix
the build tree was configured with.

No service manager, device or build tree is touched.
"""

import argparse
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

FAILURES = []
UNIT_TMPFILES_RULE = "d /run/lock/irmv 0700 irmv-sdk irmv-sdk -"


def check(condition, message):
    if condition:
        return True
    FAILURES.append(message)
    print("FAIL: " + message)
    return False


def render_template(path: Path, **values: str) -> str:
    text = path.read_text(encoding="utf-8")
    for key, value in values.items():
        text = text.replace(f"@{key}@", value)
    return text


def full_dir(prefix: Path, directory: str) -> Path:
    path = Path(directory)
    return path if path.is_absolute() else prefix / path


def logical_lines(text: str) -> list[str]:
    """Join systemd continuations before parsing.

    A trailing backslash is replaced by a space and the following physical
    line is appended; comment-only and empty lines inside a continuation are
    ignored. This keeps a wrapped directive from disappearing or being read as
    two different settings.
    """
    lines = []
    pending = None
    for raw in text.splitlines():
        line = raw.strip()
        if pending is None:
            if not line or line.startswith(("#", ";")):
                continue
            if line.endswith("\\"):
                pending = line[:-1] + " "
                continue
            lines.append(line)
            continue
        if not line or line.startswith(("#", ";")):
            continue
        if line.endswith("\\"):
            pending += line[:-1] + " "
            continue
        lines.append(pending + line)
        pending = None
    if pending is not None:
        lines.append(pending)
    return lines


def parse_unit(text: str) -> dict:
    values = {}
    for raw in logical_lines(text):
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith("["):
            continue
        key, separator, value = line.partition("=")
        if separator:
            values.setdefault(key.strip(), []).append(value.strip())
    return values


def parse_sections(text: str) -> dict:
    sections = {}
    section = None
    for raw in logical_lines(text):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1]
            sections.setdefault(section, {})
            continue
        if section is None:
            continue
        key, separator, value = line.partition("=")
        if separator:
            sections[section].setdefault(key.strip(), []).append(value.strip())
    return sections


def render(
    source: Path,
    prefix: Path,
    bindir: str,
    sysconfdir: str,
    datadir: str,
    statedir: str,
    cmake: str,
    expect_failure: bool = False,
    service_user: str = "irmv-sdk",
    service_group: str = "irmv-sdk",
) -> str:
    output = prefix.parent / (prefix.name + ".service")
    completed = subprocess.run(
        [
            cmake,
            f"-DIRMV_UNIT_TEMPLATE={source / 'packaging/systemd/irmv-sdk.service.in'}",
            f"-DIRMV_UNIT_OUTPUT={output}",
            f"-DIRMV_INSTALL_PREFIX={prefix}",
            f"-DIRMV_BINDIR={bindir}",
            f"-DIRMV_SYSCONFDIR={sysconfdir}",
            f"-DIRMV_DATADIR={datadir}",
            f"-DIRMV_STATEDIR={statedir}",
            f"-DIRMV_SERVICE_USER={service_user}",
            f"-DIRMV_SERVICE_GROUP={service_group}",
            "-P",
            str(source / "packaging/render_unit.cmake"),
        ],
        capture_output=True,
        text=True,
        timeout=30,
    )
    if completed.returncode != 0:
        if not expect_failure:
            print(completed.stdout + completed.stderr, file=sys.stderr)
        return ""
    return output.read_text(encoding="utf-8")


def check_unit_contract(text: str, label: str) -> bool:
    values = parse_unit(text)
    sections = parse_sections(text)
    exec_start = values.get("ExecStart", [""])[0]
    ok = True
    ok &= check(exec_start != "", f"{label}: the unit has no ExecStart line")
    execution_lines = [
        value
        for key, values in values.items()
        if key.startswith("Exec")
        for value in values
    ]
    ok &= check(
        all("--arm-real" not in value for value in execution_lines),
        f"{label}: the shipped unit must not arm real motion",
    )
    ok &= check(
        "Restart=no" in text,
        f"{label}: the unit must not restart a once-authorized invocation",
    )
    ok &= check(
        "Restart=on-failure" not in text and "Restart=always" not in text,
        f"{label}: an automatic restart is not allowed",
    )
    ok &= check(
        not any(line.strip() == "[Install]" for line in text.splitlines())
        and "WantedBy" not in values,
        f"{label}: the terminal session must not be enabled as a boot daemon",
    )
    ok &= check(
        "StandardInput=tty" in text,
        f"{label}: the application needs a terminal, not /dev/null EOF",
    )
    ok &= check("TTYPath=" in text, f"{label}: a terminal input unit must name its tty")
    ok &= check(
        "--stop-all" in exec_start,
        f"{label}: the unit must stop the runtime with the application",
    )
    ok &= check(
        "--require-network-namespace /run/netns/irmv-dds" in exec_start,
        f"{label}: the launcher must verify the inherited network namespace",
    )
    ok &= check(
        "User=irmv-sdk" in text, f"{label}: the unit must run as the service user"
    )
    ok &= check(
        "Group=irmv-sdk" in text, f"{label}: the unit must run as the service group"
    )
    ok &= check(
        "ReadWritePaths=/run/lock/irmv" in text,
        f"{label}: the lease directory must stay writable",
    )
    ok &= check(
        sections.get("Service", {}).get("NetworkNamespacePath")
        == ["/run/netns/irmv-dds"],
        f"{label}: [Service] must use the provisioned DDS namespace",
    )
    ok &= check(
        sections.get("Unit", {}).get("AssertPathExists") == ["/run/netns/irmv-dds"],
        f"{label}: [Unit] must assert the provisioned DDS namespace",
    )
    ok &= check(
        "PrivateNetwork" not in values,
        f"{label}: isolation must use the explicit namespace path, not PrivateNetwork",
    )
    return ok


def check_rendered(source: Path, cmake: str, temporary: Path) -> bool:
    ok = True
    prefix = temporary / "opt/irmv"
    bindir = "bin"
    sysconfdir = "etc"
    datadir = "share"
    statedir = "/var/lib/irmv"
    rendered = render(source, prefix, bindir, sysconfdir, datadir, statedir, cmake)
    ok &= check(rendered != "", "the service unit did not render for a staging prefix")
    if not rendered:
        return False
    ok &= check_unit_contract(rendered, "rendered unit")
    values = parse_unit(rendered)
    ok &= check(
        values.get("ExecStart")
        == [
            f"{prefix / bindir}/irmv-sdk "
            f"--config {prefix / sysconfdir}/irmv/run.json --stop-all "
            "--require-network-namespace /run/netns/irmv-dds"
        ],
        "the unit ExecStart does not name the install prefix it was rendered for",
    )
    ok &= check(
        values.get("Documentation") == [f"file:{prefix / datadir}/irmv/README.md"],
        "the unit documentation path does not follow the install prefix",
    )
    ok &= check(
        values.get("WorkingDirectory") == [statedir],
        "the unit working directory is not the statedir",
    )
    ok &= check(
        not re.search(r"@[A-Za-z0-9_]+@", rendered),
        "the rendered unit still contains an unresolved placeholder",
    )

    # A second prefix must produce its own paths: the renderer must take the
    # install prefix, never a compile-time default.
    other = temporary / "srv/robot"
    other_unit = render(source, other, bindir, sysconfdir, datadir, statedir, cmake)
    other_values = parse_unit(other_unit)
    ok &= check(
        other_values.get("ExecStart", [""])[0].startswith(f"{other / bindir}/"),
        "a second install prefix did not change the unit paths",
    )
    ok &= check(
        str(prefix) not in other_unit,
        "the unit of one prefix leaked into the unit of another",
    )

    # The service identity is an install-time input, not a hard-coded account.
    override = render(
        source,
        prefix,
        bindir,
        sysconfdir,
        datadir,
        statedir,
        cmake,
        service_user="sdk-service",
        service_group="sdk-devices",
    )
    override_values = parse_unit(override)
    ok &= check(
        override_values.get("User") == ["sdk-service"]
        and override_values.get("Group") == ["sdk-devices"],
        "the unit renderer ignored the configured service identity",
    )

    # An absolute GNUInstallDirs directory is used unchanged and must not be
    # joined to the prefix again.
    absolute_bindir = "/opt/irmv-absolute/bin"
    absolute_unit = render(
        source, prefix, absolute_bindir, sysconfdir, datadir, statedir, cmake
    )
    absolute_values = parse_unit(absolute_unit)
    ok &= check(
        absolute_values.get("ExecStart", [""])[0].startswith(
            f"{absolute_bindir}/irmv-sdk"
        ),
        "an absolute bindir was not used unchanged by the unit renderer",
    )

    # A path systemd cannot take as one word/specifier-free string is refused
    # instead of producing a service that parses differently at runtime.
    for unsafe in ("irmv sdk", "irmv%20sdk"):
        unsafe_prefix = temporary / f"opt/{unsafe}"
        ok &= check(
            render(
                source,
                unsafe_prefix,
                bindir,
                sysconfdir,
                datadir,
                statedir,
                cmake,
                expect_failure=True,
            )
            == "",
            f"the renderer accepted an unsafe prefix {unsafe!r}",
        )
    return ok


def check_static_assets(source: Path) -> bool:
    tmpfiles = render_template(
        source / "packaging/tmpfiles.d/irmv.conf.in",
        IRMV_SERVICE_USER="irmv-sdk",
        IRMV_SERVICE_GROUP="irmv-sdk",
    )
    rules = render_template(
        source / "packaging/udev/99-irmv-usbcan.rules.in",
        IRMV_DEVICE_GROUP="irmv-devices",
        IRMV_CAN_USB_VENDOR="04d8",
        IRMV_CAN_USB_PRODUCT="0053",
        IRMV_IMU_USB_VENDOR="1a86",
        IRMV_IMU_USB_PRODUCT="55d4",
    )
    readme = (source / "packaging/README.md").read_text(encoding="utf-8")
    ok = True
    rule_lines = [
        line.split()
        for line in tmpfiles.splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    ok &= check(
        len(rule_lines) == 1
        and " ".join(rule_lines[0]) == UNIT_TMPFILES_RULE
        and len(rule_lines[0]) == 6
        and rule_lines[0][2] == "0700"
        and rule_lines[0][3] == "irmv-sdk"
        and rule_lines[0][4] == "irmv-sdk",
        "tmpfiles must create the lease directory as 0700 irmv-sdk:irmv-sdk",
    )
    ok &= check('SUBSYSTEM=="usb"' in rules, "the CAN adapter rule is missing")
    ok &= check('SUBSYSTEM=="tty"' in rules, "the IMU serial rule is missing")
    ok &= check(
        'GROUP="irmv-devices"' in rules,
        "the device rules do not grant the device group",
    )
    ok &= check(
        'ATTR{idVendor}=="04d8"' in rules and 'ATTR{idProduct}=="0053"' in rules,
        "the CAN adapter rule does not use the deployed default id",
    )
    ok &= check(
        not re.search(r"@[A-Za-z0-9_]+@", tmpfiles + rules),
        "a packaging template still contains an unresolved placeholder",
    )
    ok &= check(
        "RUN+=" not in rules and "SYSTEMD_WANTS" not in rules,
        "a device rule must not start a process",
    )
    for phrase in (
        "systemd-tmpfiles --create",
        "/run/lock/irmv",
        "DESTDIR",
        "--prefix",
        "not a daemon",
        "Restart=no",
        "--arm-real",
        "--stop-all",
        "Licensing",
    ):
        ok &= check(phrase in readme, f"the packaging README omits {phrase!r}")
    return ok


def check_installed(
    prefix: Path, bindir: str, sysconfdir: str, datadir: str, libdir: str
) -> bool:
    ok = True
    unit_path = full_dir(prefix, libdir) / "systemd/system/irmv-sdk.service"
    tmpfiles_path = full_dir(prefix, libdir) / "tmpfiles.d/irmv.conf"
    rules_path = full_dir(prefix, libdir) / "udev/rules.d/99-irmv-usbcan.rules"
    readme_path = full_dir(prefix, datadir) / "irmv/README.md"
    for path in (unit_path, tmpfiles_path, rules_path, readme_path):
        ok &= check(path.is_file(), f"the installed packaging asset is missing: {path}")
    if not unit_path.is_file():
        return False
    unit = unit_path.read_text(encoding="utf-8")
    ok &= check_unit_contract(unit, "installed unit")
    ok &= check(
        not re.search(r"@[A-Za-z0-9_]+@", unit),
        "the installed unit still contains an unresolved placeholder",
    )
    values = parse_unit(unit)
    exec_start = values.get("ExecStart", [""])[0]
    try:
        executable = Path(shlex.split(exec_start)[0])
    except (IndexError, ValueError):
        executable = Path("")
        ok &= check(False, "the installed unit has no runnable ExecStart")
    ok &= check(
        executable.is_absolute()
        and executable.is_file()
        and os.access(executable, os.X_OK),
        f"the installed unit starts a missing launcher: {executable}",
    )
    # An explicit absolute bindir intentionally lives outside the prefix; only
    # a relative bindir is required to resolve into the installed tree.
    if not Path(bindir).is_absolute():
        resolved_prefix = prefix.resolve()
        try:
            executable.resolve().relative_to(resolved_prefix)
            inside = True
        except ValueError:
            inside = False
        ok &= check(
            inside, "the installed unit does not point into the installed prefix"
        )
    ok &= check(
        values.get("ExecStart")
        == [
            f"{full_dir(prefix, bindir)}/irmv-sdk "
            f"--config {full_dir(prefix, sysconfdir)}/irmv/run.json --stop-all "
            "--require-network-namespace /run/netns/irmv-dds"
        ],
        "the installed unit does not name the installed prefix and config",
    )
    ok &= check(
        values.get("Documentation") == [f"file:{readme_path}"],
        "the installed unit does not document the installed README",
    )
    if tmpfiles_path.is_file():
        installed_tmpfiles = tmpfiles_path.read_text(encoding="utf-8")
        ok &= check(
            any(
                " ".join(line.split()) == UNIT_TMPFILES_RULE
                for line in installed_tmpfiles.splitlines()
                if line.strip() and not line.lstrip().startswith("#")
            ),
            "the installed tmpfiles asset does not create the lease directory",
        )
    if rules_path.is_file():
        installed_rules = rules_path.read_text(encoding="utf-8")
        ok &= check(
            'SUBSYSTEM=="usb"' in installed_rules,
            "the installed udev rule lost the CAN adapter entry",
        )
    if readme_path.is_file():
        installed_readme = readme_path.read_text(encoding="utf-8")
        ok &= check(
            "systemd-tmpfiles --create" in installed_readme,
            "the installed README does not register the tmpfiles asset",
        )
        ok &= check(
            "not a daemon" in installed_readme,
            "the installed README still promises a daemon",
        )
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", help="repository source directory")
    parser.add_argument(
        "--installed-prefix",
        type=Path,
        help="inspect the final assets of this installed prefix",
    )
    parser.add_argument("--cmake", default=shutil.which("cmake") or "cmake")
    parser.add_argument("--bindir", default="bin")
    parser.add_argument("--sysconfdir", default="etc")
    parser.add_argument("--datadir", default="share")
    parser.add_argument("--libdir", default="lib")
    arguments = parser.parse_args()

    source = Path(arguments.source).resolve()
    ok = check_static_assets(source)
    with tempfile.TemporaryDirectory() as directory:
        ok &= check_rendered(source, arguments.cmake, Path(directory))
    if arguments.installed_prefix is not None:
        ok &= check_installed(
            Path(arguments.installed_prefix).resolve(),
            arguments.bindir,
            arguments.sysconfdir,
            arguments.datadir,
            arguments.libdir,
        )
    if ok:
        print("packaging assets contract passed")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
