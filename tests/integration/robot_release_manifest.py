"""Check the installed robot release identity against its checkout and build cache."""

import argparse
import hashlib
import json
import subprocess
from pathlib import Path


def field(document, path):
    value = document
    for part in path.split("."):
        if not isinstance(value, dict) or part not in value:
            raise SystemExit(f"manifest has no {path}")
        value = value[part]
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix", type=Path)
    parser.add_argument("source", type=Path)
    args = parser.parse_args()
    prefix = args.prefix.resolve()
    source = args.source.resolve()

    def manifest(binary):
        completed = subprocess.run(
            [str(prefix / "bin" / binary), "--build-manifest"],
            capture_output=True,
            text=True,
            timeout=30,
            cwd=str(prefix),
        )
        if completed.returncode != 0:
            raise SystemExit(
                f"{binary} --build-manifest exited {completed.returncode}:\n"
                + completed.stdout
                + completed.stderr
            )
        if not completed.stdout.endswith("\n") or completed.stdout.count("\n") != 1:
            raise SystemExit(f"{binary} --build-manifest is not one JSON line")
        return json.loads(completed.stdout)

    runtime = manifest("robot_runtime")
    application = manifest("application")
    failures = []
    if runtime != application:
        failures.append("the runtime and application manifests disagree")

    head = subprocess.check_output(
        ["git", "-C", str(source), "rev-parse", "HEAD"], text=True
    ).strip()

    cache_lines = (source / "build/robot/CMakeCache.txt").read_text().splitlines()

    def cache(name):
        for line in cache_lines:
            if line.startswith(name + ":"):
                return line.split("=", 1)[1]
        raise SystemExit(f"the build cache has no {name}")

    pins_path = Path(cache("IRMV_PINS_FILE"))
    pins_bytes = pins_path.read_bytes()
    pins = json.loads(pins_bytes)

    onnx_version = cache("IRMV_ONNXRUNTIME_VERSION")
    onnx_sha256 = cache("IRMV_ONNXRUNTIME_SHA256")
    expected = {
        "schema": "irmv-build-manifest/2",
        "sdk_git_sha": head,
        "source_dirty": "FALSE",
        "clean_gate": "required",
        "build_type": "Release",
        "flags.real_backend": True,
        "flags.application": True,
        "flags.maintenance": True,
        "flags.sanitize": "unknown",
        "cyclonedds.version": "11.0.1",
        "onnxruntime.used": True,
        "onnxruntime.version": onnx_version,
        "onnxruntime.sha256": onnx_sha256,
        "hardware.backend": "real",
        "hardware.pins_file": str(cache("IRMV_PINS_FILE")),
        "hardware.pins_sha256": hashlib.sha256(pins_bytes).hexdigest(),
        "hardware.irmv_control.commit": pins["irmv_control"]["commit"],
        "hardware.yis_imu_driver.commit": pins["yis_imu_driver"]["commit"],
        "hardware.vendor_library.sha256": pins["vendor_library"]["sha256"],
        "hardware.vendor_library.elf_machine": pins["vendor_library"]["elf_machine"],
    }
    for path, wanted in expected.items():
        actual = field(runtime, path)
        if actual != wanted:
            failures.append(f"{path}: {actual!r} != {wanted!r}")

    for path in (
        "compiler",
        "cyclonedds.c",
        "cyclonedds.cxx",
        "nlohmann_json",
        "hardware.irmv_control.path",
        "hardware.yis_imu_driver.path",
        "hardware.vendor_library.path",
    ):
        value = field(runtime, path)
        if not isinstance(value, str) or not value or value == "unknown":
            failures.append(f"{path}: unusable value {value!r}")

    # Absolute checkout paths are build-input facts, not constants: assert
    # their shape and that they are inside this checkout.
    for path in (
        "hardware.irmv_control.path",
        "hardware.yis_imu_driver.path",
        "hardware.vendor_library.path",
    ):
        value = Path(field(runtime, path))
        if not value.is_absolute() or not value.is_relative_to(source):
            failures.append(f"{path}: {value} is not inside the checkout")
    vendor_manifest_path = field(runtime, "hardware.vendor_library.path")
    if not vendor_manifest_path.endswith(
        "ThirdParty/controlcanfd/libs/libcontrolcanfd.so"
    ):
        failures.append(
            "hardware.vendor_library.path does not name the pinned vendor library"
        )

    # The installed binary must carry the same commit it reports.
    binary = (prefix / "bin/robot_runtime").read_bytes()
    if f'"sdk_git_sha":"{head}"'.encode() not in binary:
        failures.append("the installed runtime does not embed the reported commit")

    vendor = prefix / cache("CMAKE_INSTALL_LIBDIR") / "libcontrolcanfd.so"
    if not vendor.is_file():
        failures.append("the installed vendor library is missing")
    else:
        digest = hashlib.sha256(vendor.read_bytes()).hexdigest()
        if digest != pins["vendor_library"]["sha256"]:
            failures.append(
                f"installed vendor SHA-256 {digest} != pin "
                f"{pins['vendor_library']['sha256']}"
            )
        if digest != field(runtime, "hardware.vendor_library.sha256"):
            failures.append("the installed vendor SHA-256 differs from the manifest")

    if failures:
        raise SystemExit("release manifest check failed:\n  " + "\n  ".join(failures))
    print(
        "release manifest matches the checkout, the pins and the installed "
        "vendor library"
    )


if __name__ == "__main__":
    main()
