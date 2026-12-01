#!/usr/bin/env python3
"""The generated SDK revision and build manifest, through the real module path.

Usage: build_identity_test.py <source directory>

A temporary minimal Git repository includes cmake/BuildIdentity.cmake and
builds a small library plus a probe against it, so the test exercises the same
generated source, add_dependencies path and library the two processes link -
not a reimplementation of the generator. It then proves:

  * building a fresh repository embeds commit A;
  * building again with the same SHA leaves the generated file untouched;
  * after commit B, a build without reconfiguring updates the embedded SHA;
  * the source repository's HEAD is never changed;
  * a source copy whose .git was removed embeds "unknown";
  * untracked files are ignored, but tracked edits inside a pinned submodule
    are not;
  * a release configure accepts a clean tree and refuses a dirty/unknown one;
  * a release build re-checks the tree, so a tree that becomes dirty after a
    clean configure fails every build, while a new clean commit is accepted;
  * a development build records "dirty" instead of refusing it;
  * the Real manifest consumes the record HardwareDependencies validated, with
    the pins-file digest, resolved checkout roots/HEADs, vendor digest and a
    numeric ELF machine, while a fake build claims no hardware dependency;
  * a release build re-checks the recorded pins bytes, vendor digest and the
    external IRMVControl/YIS checkout roots, HEADs and tracked cleanliness, so a
    mutation after a clean configure fails the next build; a development build
    keeps the configure-time record frozen;
  * a shipped tool that does not link the manifest still fails a release build
    of its own target when the tree is dirty or has lost Git;
  * the make-real path builds from canonical roots, so retargeting a checkout
    symlink after configure cannot change the built source, and the CAN import
    names the verified vendor library;
  * the ONNX archive digest and the salient build flags are embedded.

Every temporary directory is removed in the finally block.
"""

import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

FAILURES = []
SHA_PATTERN = re.compile(r'constexpr char kSdkGitSha\[\] = "([^"]*)";')

FIXTURE_CMAKE = """\
cmake_minimum_required(VERSION 3.22)
project(irmv_build_identity_fixture LANGUAGES CXX)
{hardware_prelude}include("{module}")
irmv_add_build_identity(irmv_build_identity)
add_executable(identity_probe main.cpp)
target_compile_features(identity_probe PRIVATE cxx_std_17)
target_link_libraries(identity_probe PRIVATE irmv_build_identity)

# A shipped tool that prints no manifest: it must still run the release gate
# even when only its own target is built.
add_executable(shipped_probe shipped_probe.cpp)
target_compile_features(shipped_probe PRIVATE cxx_std_17)
irmv_add_build_identity_gate(shipped_probe)
"""

REAL_PRELUDE = """\
include("{hardware_module}")
find_package(Python3 COMPONENTS Interpreter REQUIRED)
irmv_require_real_dependency(_irmv_vendor_path _irmv_vendor_dir)
"""

REAL_MAKE_CMAKE = """\
cmake_minimum_required(VERSION 3.22)
project(irmv_real_make_fixture LANGUAGES CXX)
include("{hardware_module}")
irmv_make_real_backend_available()
file(WRITE "${{CMAKE_BINARY_DIR}}/validated_control.txt"
     "${{IRMV_VALIDATED_IRMV_CONTROL_PATH}}")
file(WRITE "${{CMAKE_BINARY_DIR}}/validated_yis.txt"
     "${{IRMV_VALIDATED_YIS_IMU_PATH}}")
get_target_property(_can_imported controlcanfd IMPORTED_LOCATION)
file(WRITE "${{CMAKE_BINARY_DIR}}/validated_vendor.txt" "${{_can_imported}}")
"""

FIXTURE_CONTROL_CMAKE = """\
cmake_minimum_required(VERSION 3.16)
project(fixture_control LANGUAGES CXX)
add_library(fixture_control STATIC fixture.cpp)
file(WRITE "${CMAKE_BINARY_DIR}/control_source.txt"
     "${CMAKE_CURRENT_SOURCE_DIR}")
add_library(controlcanfd SHARED IMPORTED GLOBAL)
set_target_properties(controlcanfd PROPERTIES
  IMPORTED_LOCATION
    "${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty/controlcanfd/libs/libcontrolcanfd.so"
  IMPORTED_NO_SONAME TRUE)
if(IRMV_YIS_IMU_SOURCE_DIR)
  add_subdirectory("${IRMV_YIS_IMU_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/yis_imu")
endif()
"""

FIXTURE_YIS_CMAKE = """\
cmake_minimum_required(VERSION 3.16)
project(fixture_yis LANGUAGES CXX)
add_library(yis_imu_driver SHARED driver.cpp)
add_library(serial SHARED serial.cpp)
file(WRITE "${CMAKE_BINARY_DIR}/yis_source.txt" "${CMAKE_CURRENT_SOURCE_DIR}")
"""

FIXTURE_MAIN = """\
#include <cstdio>
#include <string_view>

#include "irmv/build_identity.hpp"

int main() {
  const std::string_view sha = irmv::SdkGitSha();
  const std::string_view dirty = irmv::SdkBuildSourceDirty();
  const std::string_view manifest = irmv::SdkBuildManifestJson();
  std::printf("%.*s\\n", static_cast<int>(sha.size()), sha.data());
  std::printf("%.*s\\n", static_cast<int>(dirty.size()), dirty.data());
  std::printf("%.*s\\n", static_cast<int>(manifest.size()), manifest.data());
  return 0;
}
"""


def check(condition, message):
    if condition:
        return True
    FAILURES.append(message)
    print("FAIL: " + message)
    return False


def run(command, cwd=None, env=None):
    completed = subprocess.run(
        [str(item) for item in command],
        cwd=str(cwd) if cwd else None,
        env=env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if completed.returncode != 0:
        print("command failed: " + " ".join(str(item) for item in command))
        print(completed.stdout)
    return completed


def git(repo, *arguments, env=None):
    return run(["git", "-C", repo, *arguments], env=env)


def head(repo, env=None):
    completed = git(repo, "rev-parse", "HEAD", env=env)
    check(completed.returncode == 0, "git rev-parse HEAD in " + str(repo))
    return completed.stdout.strip()


def commit(repo, text, message, env):
    (repo / "tracked.txt").write_text(text, encoding="utf-8")
    added = git(repo, "add", "tracked.txt", env=env)
    check(added.returncode == 0, "git add in the fixture repository")
    committed = git(
        repo, "-c", "commit.gpgsign=false", "commit", "-m", message, env=env
    )
    check(committed.returncode == 0, "git commit " + message)
    return head(repo, env=env)


def generated_sha(build_dir):
    generated = build_dir / "generated" / "build_identity.cpp"
    if not generated.is_file():
        return None
    match = SHA_PATTERN.search(generated.read_text(encoding="utf-8"))
    return match.group(1) if match else None


def probe(build_dir):
    completed = run([build_dir / "identity_probe"])
    if completed.returncode != 0:
        return None
    return completed.stdout.splitlines()


def probe_sha(build_dir):
    lines = probe(build_dir)
    return lines[0].strip() if lines else None


def probe_dirty(build_dir):
    lines = probe(build_dir)
    return lines[1].strip() if lines and len(lines) > 1 else None


def probe_manifest(build_dir):
    lines = probe(build_dir)
    if not lines or len(lines) < 3:
        return None
    try:
        return json.loads(lines[2])
    except json.JSONDecodeError:
        return None


def configure(source, build, env, extra=()):
    return run(
        ["cmake", "-S", source, "-B", build, "-DCMAKE_BUILD_TYPE=Debug", *extra],
        env=env,
    )


def configure_and_build(source, build, env, extra=()):
    configured = configure(source, build, env, extra)
    if not check(configured.returncode == 0, "configure " + str(source)):
        return False
    built = run(["cmake", "--build", build, "-j2"], env=env)
    return check(built.returncode == 0, "build " + str(build))


def write_fixture(source, module, hardware_module=None):
    (source / "include" / "irmv").mkdir(parents=True, exist_ok=True)
    prelude = ""
    if hardware_module is not None:
        prelude = REAL_PRELUDE.format(hardware_module=hardware_module.as_posix())
    (source / "CMakeLists.txt").write_text(
        FIXTURE_CMAKE.format(module=module.as_posix(), hardware_prelude=prelude),
        encoding="utf-8",
    )
    (source / "main.cpp").write_text(FIXTURE_MAIN, encoding="utf-8")
    (source / "shipped_probe.cpp").write_text(
        "int main() { return 0; }\n", encoding="utf-8"
    )


def elf_machine(path):
    data = path.read_bytes()
    if data[:4] != b"\x7fELF" or len(data) < 20:
        raise ValueError(str(path) + " is not an ELF file")
    endian = "<" if data[5] == 1 else ">"
    return struct.unpack_from(endian + "H", data, 18)[0]


def git_commit_all(repo, message, env):
    added = git(repo, "add", "-A", env=env)
    check(added.returncode == 0, "git add -A in " + str(repo))
    committed = git(
        repo, "-c", "commit.gpgsign=false", "commit", "-m", message, env=env
    )
    check(committed.returncode == 0, "git commit in " + str(repo))
    return head(repo, env=env)


def make_real_dependencies(root, env):
    """Synthetic checkouts that go through the real HardwareDependencies path."""
    control = root / "control"
    yis = root / "yis"
    for repo, files in (
        (control, {".gitignore": "ThirdParty/\n"}),
        (yis, {"driver.txt": "imu\n"}),
    ):
        repo.mkdir(parents=True)
        check(
            run(["git", "init", "-q", repo], env=env).returncode == 0,
            "git init " + str(repo),
        )
        for key, value in (
            ("user.name", "Build Identity Test"),
            ("user.email", "identity@example.invalid"),
        ):
            git(repo, "config", key, value, env=env)
        for relative, content in files.items():
            path = repo / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8")

    # A minimal CMake project lets the same fixture exercise the canonical
    # add_subdirectory path; the Real contract tests above only call the
    # validation functions directly.
    (control / "CMakeLists.txt").write_text(FIXTURE_CONTROL_CMAKE, encoding="utf-8")
    (control / "fixture.cpp").write_text("int fixture_control();\n", encoding="utf-8")
    (yis / "CMakeLists.txt").write_text(FIXTURE_YIS_CMAKE, encoding="utf-8")
    (yis / "driver.cpp").write_text("int yis_driver();\n", encoding="utf-8")
    (yis / "serial.cpp").write_text("int yis_serial();\n", encoding="utf-8")

    # The vendor library is a build input of the checkout, not necessarily a
    # tracked file there: leaving it untracked isolates the digest check from
    # the checkout-cleanliness check.
    (control / "include/hardware").mkdir(parents=True)
    (control / "include/hardware/runtime_io.h").write_text(
        "// fixture\n", encoding="utf-8"
    )
    control_commit = git_commit_all(control, "control pin", env)
    vendor = control / "ThirdParty/controlcanfd/libs/libcontrolcanfd.so"
    vendor.parent.mkdir(parents=True)
    source_elf = Path("/bin/true")
    if not source_elf.is_file():
        raise RuntimeError("the fixture needs an ELF file for the vendor check")
    vendor.write_bytes(source_elf.read_bytes())
    yis_commit = git_commit_all(yis, "imu pin", env)

    pins = root / "hardware-pins.json"
    vendor_sha = hashlib.sha256(vendor.read_bytes()).hexdigest()
    pins.write_text(
        json.dumps(
            {
                "irmv_control": {"commit": control_commit},
                "yis_imu_driver": {"commit": yis_commit},
                "vendor_library": {
                    "sha256": vendor_sha,
                    "elf_machine": elf_machine(vendor),
                },
            }
        ),
        encoding="utf-8",
    )
    return {
        "control": control,
        "yis": yis,
        "vendor": vendor,
        "pins": pins,
        "control_commit": control_commit,
        "yis_commit": yis_commit,
        "pins_sha": hashlib.sha256(pins.read_bytes()).hexdigest(),
        "vendor_sha": vendor_sha,
        "elf_machine": elf_machine(vendor),
    }


def check_canonical_hardware_roots(
    temporary_root, environment, hardware_module, elf_tool
):
    """A symlink retarget after configure cannot change the built source."""
    deps = make_real_dependencies(temporary_root / "canonical-deps", environment)
    aliases = temporary_root / "canonical-aliases"
    aliases.mkdir()
    control_alias = aliases / "control"
    yis_alias = aliases / "yis"
    control_alias.symlink_to(deps["control"], target_is_directory=True)
    yis_alias.symlink_to(deps["yis"], target_is_directory=True)
    project = temporary_root / "canonical-project"
    (project / "tools").mkdir(parents=True)
    shutil.copyfile(elf_tool, project / "tools" / "check_elf_machine.py")
    (project / "CMakeLists.txt").write_text(
        REAL_MAKE_CMAKE.format(hardware_module=hardware_module.as_posix()),
        encoding="utf-8",
    )
    build = temporary_root / "canonical-build"
    configured = run(
        [
            "cmake",
            "-S",
            project,
            "-B",
            build,
            "-DCMAKE_BUILD_TYPE=Debug",
            "-DIRMV_ENABLE_REAL_BACKEND=ON",
            "-DIRMV_IRMV_CONTROL_SOURCE_DIR=" + str(control_alias),
            "-DIRMV_YIS_IMU_SOURCE_DIR=" + str(yis_alias),
            "-DIRMV_PINS_FILE=" + str(deps["pins"]),
        ],
        env=environment,
    )
    if not check(
        configured.returncode == 0,
        "the make-real fixture configures through symlinked checkouts",
    ):
        return
    control_root = deps["control"].resolve()
    yis_root = deps["yis"].resolve()
    vendor = deps["vendor"].resolve()
    check(
        (build / "control_source.txt").read_text().strip() == str(control_root),
        "add_subdirectory builds the validated canonical control root",
    )
    check(
        (build / "yis_source.txt").read_text().strip() == str(yis_root),
        "the nested YIS source is the validated canonical root",
    )
    check(
        (build / "validated_vendor.txt").read_text().strip() == str(vendor),
        "the CAN import binds to the verified vendor library",
    )
    control_alias.unlink()
    yis_alias.unlink()
    control_alias.symlink_to(temporary_root / "missing-control")
    yis_alias.symlink_to(temporary_root / "missing-yis")
    built = run(["cmake", "--build", build, "-j2"], env=environment)
    check(
        built.returncode == 0,
        "a symlink retarget after configure does not break the configured build",
    )
    check(
        (build / "control_source.txt").read_text().strip() == str(control_root)
        and (build / "yis_source.txt").read_text().strip() == str(yis_root),
        "the built source stays on the validated canonical roots",
    )


def check_real_record(build, deps, onnx_sha, message=""):
    manifest = probe_manifest(build)
    if manifest is None:
        check(False, "the Real probe reports a JSON manifest " + message)
        return
    hardware = manifest.get("hardware") or {}
    check(
        hardware.get("pins_file") == str(deps["pins"]),
        "the manifest names the validated IRMV_PINS_FILE " + message,
    )
    check(
        hardware.get("pins_sha256") == deps["pins_sha"],
        "the manifest digests the exact validated pins bytes " + message,
    )
    check(
        (hardware.get("irmv_control") or {}).get("commit") == deps["control_commit"]
        and (hardware.get("irmv_control") or {}).get("path")
        == str(deps["control"].resolve()),
        "the manifest names the validated IRMVControl root and HEAD " + message,
    )
    check(
        (hardware.get("yis_imu_driver") or {}).get("commit") == deps["yis_commit"]
        and (hardware.get("yis_imu_driver") or {}).get("path")
        == str(deps["yis"].resolve()),
        "the manifest names the validated YIS IMU root and HEAD " + message,
    )
    vendor = hardware.get("vendor_library") or {}
    check(
        vendor.get("path") == str(deps["vendor"].resolve())
        and vendor.get("sha256") == deps["vendor_sha"],
        "the manifest names the validated vendor path and digest " + message,
    )
    check(
        isinstance(vendor.get("elf_machine"), int)
        and vendor.get("elf_machine") == deps["elf_machine"],
        "the manifest emits elf_machine as a JSON number " + message,
    )
    flags = manifest.get("flags") or {}
    check(
        flags.get("real_backend") is True and flags.get("application") is True,
        "the manifest records the Real/application flags " + message,
    )
    onnx = manifest.get("onnxruntime") or {}
    check(
        onnx.get("used") is True
        and onnx.get("version") == "9.9.9"
        and onnx.get("sha256") == onnx_sha,
        "the manifest names the ONNX release and archive digest " + message,
    )


def check_manifest(build, sha, dirty, clean_gate, real=False, message=""):
    manifest = probe_manifest(build)
    if not check(manifest is not None, "the probe reports a JSON manifest " + message):
        return None
    check(
        manifest.get("schema") == "irmv-build-manifest/2",
        "the manifest names its schema " + message,
    )
    check(
        manifest.get("sdk_git_sha") == sha,
        "the manifest carries the expected commit " + message,
    )
    check(
        manifest.get("source_dirty") == dirty,
        "the manifest records source_dirty=%s %s" % (dirty, message),
    )
    check(
        manifest.get("clean_gate") == clean_gate,
        "the manifest records the clean gate %s %s" % (clean_gate, message),
    )
    flags = manifest.get("flags") or {}
    check(
        flags.get("real_backend") is real,
        "the manifest records real_backend=%s %s" % (real, message),
    )
    hardware = manifest.get("hardware") or {}
    check(
        hardware.get("backend") == ("real" if real else "fake"),
        "the manifest records the effective hardware backend " + message,
    )
    if not real:
        check(
            "irmv_control" not in hardware and "vendor_library" not in hardware,
            "a fake build claims no hardware dependency " + message,
        )
    return manifest


def main():
    source_root = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
    module = source_root / "cmake" / "BuildIdentity.cmake"
    hardware_module = source_root / "cmake" / "HardwareDependencies.cmake"
    elf_tool = source_root / "tools" / "check_elf_machine.py"
    header = source_root / "include" / "irmv" / "build_identity.hpp"
    for required in (module, hardware_module, elf_tool, header):
        if not required.is_file():
            print("FAIL: missing fixture input " + str(required))
            return 1

    original_head = head(source_root)
    environment = os.environ.copy()
    # Keep a copied source without .git from discovering a repository above the
    # temporary root; the generator must report unknown regardless.
    temporary_root = Path(tempfile.mkdtemp(prefix="irmv-build-identity-"))
    environment["GIT_CEILING_DIRECTORIES"] = str(temporary_root)

    try:
        repository = temporary_root / "repository"
        repository.mkdir()
        initialized = run(["git", "init", "-q", repository], env=environment)
        check(initialized.returncode == 0, "git init in the temporary root")
        for key, value in (
            ("user.name", "Build Identity Test"),
            ("user.email", "identity@example.invalid"),
        ):
            check(
                git(repository, "config", key, value, env=environment).returncode == 0,
                "configure the fixture " + key,
            )

        write_fixture(repository, module)
        shutil.copyfile(header, repository / "include" / "irmv" / "build_identity.hpp")

        # An untracked pins file with invalid JSON must never be read by a fake
        # build; it also proves untracked files do not dirty the identity.
        (repository / "deps").mkdir()
        (repository / "deps" / "hardware-pins.json").write_text(
            "{not valid json\n", encoding="utf-8"
        )

        sha_a = commit(repository, "A\n", "A", environment)
        build = temporary_root / "build"
        if not configure_and_build(repository, build, environment):
            return 1
        check(generated_sha(build) == sha_a, "the generated source carries commit A")
        check(probe_sha(build) == sha_a, "the linked probe reports commit A")
        manifest = check_manifest(build, sha_a, "FALSE", "off", message="for commit A")
        if manifest is not None:
            check(
                manifest.get("build_type") == "Debug",
                "the manifest names the build type",
            )
            check(bool(manifest.get("compiler")), "the manifest names the compiler")
            onnx = manifest.get("onnxruntime") or {}
            check(
                onnx.get("used") is False,
                "a build without the application records ONNX as unused",
            )

        # A release configure accepts a clean commit and refuses a dirty one or
        # a source with no Git identity.
        release = temporary_root / "release-clean"
        clean_release = configure(
            repository, release, environment, ["-DIRMV_REQUIRE_CLEAN_BUILD=ON"]
        )
        check(
            clean_release.returncode == 0,
            "a clean commit configures a release build",
        )
        check(
            run(["cmake", "--build", release, "-j2"], env=environment).returncode == 0,
            "a clean release build succeeds",
        )
        check_manifest(release, sha_a, "FALSE", "required", message="for release A")
        check(
            run(
                ["cmake", "--build", release, "--target", "shipped_probe", "-j2"],
                env=environment,
            ).returncode
            == 0,
            "a clean release builds a shipped tool that does not link the manifest",
        )

        # A build with unchanged HEAD must not rewrite the generated source.
        generated = build / "generated" / "build_identity.cpp"
        before = generated.stat().st_mtime_ns
        time.sleep(0.02)
        check(
            run(["cmake", "--build", build, "-j2"], env=environment).returncode == 0,
            "rebuild with the same HEAD",
        )
        check(
            generated.stat().st_mtime_ns == before,
            "an unchanged SHA leaves the generated file's mtime untouched",
        )
        check(
            generated_sha(build) == sha_a,
            "an unchanged SHA leaves the embedded revision at A",
        )

        # An uncommitted tracked edit changes the manifest, not the revision:
        # the development build says it is dirty.
        (repository / "tracked.txt").write_text("dirty\n", encoding="utf-8")
        check(
            run(["cmake", "--build", build, "-j2"], env=environment).returncode == 0,
            "a development build from a dirty tree",
        )
        check(probe_sha(build) == sha_a, "a dirty tree keeps commit A")
        check_manifest(build, sha_a, "TRUE", "off", message="for a dirty dev build")

        # The release gate is not only a configure check: the same tree that
        # configured cleanly must fail the build, and keep failing on a retry
        # instead of leaving a stale clean binary behind. The tool that never
        # links the manifest is checked on its own target: a stamp-only
        # dependency would let this build produce an unchecked binary.
        unchecked = run(
            ["cmake", "--build", release, "--target", "shipped_probe", "-j2"],
            env=environment,
        )
        check(
            unchecked.returncode != 0,
            "a release build of a shipped tool fails on a dirty tree",
        )
        check(
            "IRMV_REQUIRE_CLEAN_BUILD" in unchecked.stdout,
            "the shipped-tool failure names the release gate",
        )
        for attempt in ("first", "second"):
            result = run(["cmake", "--build", release, "-j2"], env=environment)
            check(
                result.returncode != 0,
                "the %s release build from a dirty tree fails" % attempt,
            )
            check(
                "IRMV_REQUIRE_CLEAN_BUILD" in result.stdout,
                "the %s failed release build names the gate" % attempt,
            )
        check(
            generated_sha(release) == sha_a and probe_dirty(release) == "FALSE",
            "the failed release build did not rewrite the clean identity",
        )
        check(
            git(repository, "checkout", "--", "tracked.txt", env=environment).returncode
            == 0,
            "restore the tracked edit",
        )

        # An untracked file, including the invalid pins file above, does not
        # make a development build dirty.
        (repository / "notes.local").write_text("scratch\n", encoding="utf-8")
        check(
            run(["cmake", "--build", build, "-j2"], env=environment).returncode == 0,
            "a development build with untracked files",
        )
        check_manifest(
            build, sha_a, "FALSE", "off", message="for ignored untracked files"
        )

        # Real backend: run the actual HardwareDependencies validation path,
        # prove the manifest consumes that verified record without a second
        # pins parse, then prove a release build re-checks the external inputs
        # after a clean configure while a dev build keeps the frozen record.
        deps = make_real_dependencies(temporary_root / "real-deps", environment)
        onnx_sha = "4" * 64
        real_project = temporary_root / "real-project"
        write_fixture(real_project, module, hardware_module=hardware_module)
        shutil.copyfile(
            header, real_project / "include" / "irmv" / "build_identity.hpp"
        )
        (real_project / "tools").mkdir()
        shutil.copyfile(
            elf_tool,
            real_project / "tools" / "check_elf_machine.py",
        )
        check(
            run(["git", "init", "-q", real_project], env=environment).returncode == 0,
            "git init the Real fixture project",
        )
        for key, value in (
            ("user.name", "Build Identity Test"),
            ("user.email", "identity@example.invalid"),
        ):
            git(real_project, "config", key, value, env=environment)
        real_sha = git_commit_all(real_project, "real fixture", environment)
        real_common = [
            "-DIRMV_ENABLE_REAL_BACKEND=ON",
            "-DIRMV_IRMV_CONTROL_SOURCE_DIR=" + str(deps["control"]),
            "-DIRMV_YIS_IMU_SOURCE_DIR=" + str(deps["yis"]),
            "-DIRMV_PINS_FILE=" + str(deps["pins"]),
            "-DIRMV_BUILD_APPLICATION=ON",
            "-DIRMV_ONNXRUNTIME_VERSION=9.9.9",
            "-DIRMV_ONNXRUNTIME_SHA256=" + onnx_sha,
        ]
        real_dev = temporary_root / "real-dev"
        if not configure_and_build(real_project, real_dev, environment, real_common):
            return 1
        check_manifest(
            real_dev,
            real_sha,
            "FALSE",
            "off",
            real=True,
            message="for the validated Real build",
        )
        check_real_record(real_dev, deps, onnx_sha, "for the validated Real build")

        real_release = temporary_root / "real-release"
        configured = configure(
            real_project,
            real_release,
            environment,
            real_common + ["-DIRMV_REQUIRE_CLEAN_BUILD=ON"],
        )
        check(
            configured.returncode == 0,
            "a clean Real release configures from the validated record",
        )
        check(
            run(["cmake", "--build", real_release, "-j2"], env=environment).returncode
            == 0,
            "a clean Real release builds",
        )
        check_manifest(
            real_release,
            real_sha,
            "FALSE",
            "required",
            real=True,
            message="for the clean Real release",
        )
        check_real_record(real_release, deps, onnx_sha, "for the clean Real release")

        def release_must_fail(label, needle):
            result = run(["cmake", "--build", real_release, "-j2"], env=environment)
            check(result.returncode != 0, label)
            check(
                "IRMV_REQUIRE_CLEAN_BUILD" in result.stdout and needle in result.stdout,
                label + " names " + needle,
            )

        def dev_keeps_frozen_record(label):
            check(
                run(["cmake", "--build", real_dev, "-j2"], env=environment).returncode
                == 0,
                label + " leaves the development build working",
            )
            check_real_record(real_dev, deps, onnx_sha, "despite " + label)

        pins_bytes = deps["pins"].read_bytes()
        vendor_bytes = deps["vendor"].read_bytes()
        try:
            deps["vendor"].write_bytes(vendor_bytes + b"\0")
            release_must_fail(
                "a vendor library changed after configure fails the release build",
                "vendor library",
            )
            dev_keeps_frozen_record("a changed vendor library")
            deps["vendor"].write_bytes(vendor_bytes)

            deps["pins"].write_bytes(pins_bytes + b"\n")
            release_must_fail(
                "a pins file changed after configure fails the release build",
                "pins file",
            )
            dev_keeps_frozen_record("a changed pins file")
            deps["pins"].write_bytes(pins_bytes)

            moved_control = deps["control"].with_name("control-moved")
            deps["control"].rename(moved_control)
            release_must_fail(
                "a moved external checkout root fails the release build",
                "checkout root",
            )
            moved_control.rename(deps["control"])
            dev_keeps_frozen_record("a moved external checkout root")

            (deps["control"] / "extra.txt").write_text("new head\n", encoding="utf-8")
            git_commit_all(deps["control"], "moved head", environment)
            release_must_fail(
                "a moved external checkout HEAD fails the release build",
                "not the validated",
            )
            dev_keeps_frozen_record("a moved external checkout HEAD")
            check(
                git(
                    deps["control"],
                    "reset",
                    "--hard",
                    deps["control_commit"],
                    env=environment,
                ).returncode
                == 0,
                "restore the external checkout HEAD",
            )

            runtime_io = deps["control"] / "include/hardware/runtime_io.h"
            runtime_io.write_text("// dirty\n", encoding="utf-8")
            release_must_fail(
                "a tracked edit in the external checkout fails the release build",
                "has tracked",
            )
            dirty_configure = configure(
                real_project,
                temporary_root / "real-dirty-configure",
                environment,
                real_common + ["-DIRMV_REQUIRE_CLEAN_BUILD=ON"],
            )
            check(
                dirty_configure.returncode != 0 and "tracked" in dirty_configure.stdout,
                "a clean release configure refuses a dirty external checkout",
            )
            check(
                git(
                    deps["control"],
                    "checkout",
                    "--",
                    "include/hardware/runtime_io.h",
                    env=environment,
                ).returncode
                == 0,
                "restore the external tracked edit",
            )
            dev_keeps_frozen_record("a tracked edit in the external checkout")

            (deps["yis"] / "driver.txt").write_text("dirty\n", encoding="utf-8")
            release_must_fail(
                "a tracked edit in the YIS checkout fails the release build",
                "has tracked",
            )
            check(
                git(
                    deps["yis"], "checkout", "--", "driver.txt", env=environment
                ).returncode
                == 0,
                "restore the YIS tracked edit",
            )

            deps["pins"].unlink()
            release_must_fail(
                "a removed pins file fails the release build", "disappeared"
            )
        finally:
            deps["vendor"].write_bytes(vendor_bytes)
            deps["pins"].write_bytes(pins_bytes)
            if (deps["control"] / ".git").is_dir():
                git(
                    deps["control"],
                    "reset",
                    "--hard",
                    deps["control_commit"],
                    env=environment,
                )
            git(deps["yis"], "reset", "--hard", deps["yis_commit"], env=environment)

        check(
            run(["cmake", "--build", real_release, "-j2"], env=environment).returncode
            == 0,
            "the release build recovers after the inputs are restored",
        )
        check_real_record(
            real_release, deps, onnx_sha, "after restoring the external inputs"
        )

        check_canonical_hardware_roots(
            temporary_root, environment, hardware_module, elf_tool
        )

        # A new clean commit reaches the generated source through the build
        # alone; the release gate accepts it without rerunning configure.
        sha_b = commit(repository, "B\n", "B", environment)
        check(sha_b != sha_a, "commit B differs from commit A")
        check(
            generated_sha(build) == sha_a,
            "the commit alone does not rewrite the generated source",
        )
        check(
            run(["cmake", "--build", build, "-j2"], env=environment).returncode == 0,
            "the development build after commit B",
        )
        check(generated_sha(build) == sha_b, "the next build picks commit B up")
        check(probe_sha(build) == sha_b, "the relinked probe reports commit B")
        check_manifest(build, sha_b, "FALSE", "off", message="for commit B")
        check(
            run(["cmake", "--build", release, "-j2"], env=environment).returncode == 0,
            "the release build accepts a new clean commit",
        )
        check_manifest(release, sha_b, "FALSE", "required", message="for release B")

        # A dirty pinned dependency is release-relevant; an untracked scratch
        # file inside it is not. The superproject status reports exactly that
        # distinction, and the gate must not silently miss the tracked edit.
        submodule_origin = temporary_root / "submodule-origin"
        submodule_origin.mkdir()
        check(
            run(["git", "init", "-q", submodule_origin], env=environment).returncode
            == 0,
            "git init the submodule origin",
        )
        for key, value in (
            ("user.name", "Build Identity Test"),
            ("user.email", "identity@example.invalid"),
        ):
            git(submodule_origin, "config", key, value, env=environment)
        (submodule_origin / "dependency.txt").write_text("pinned\n", encoding="utf-8")
        git(submodule_origin, "add", "dependency.txt", env=environment)
        check(
            git(
                submodule_origin,
                "-c",
                "commit.gpgsign=false",
                "commit",
                "-m",
                "dependency",
                env=environment,
            ).returncode
            == 0,
            "commit the submodule origin",
        )
        check(
            git(
                repository,
                "-c",
                "protocol.file.allow=always",
                "submodule",
                "add",
                "-q",
                submodule_origin,
                "pinned_dependency",
                env=environment,
            ).returncode
            == 0,
            "add the pinned submodule",
        )
        check(
            git(repository, "add", "-A", env=environment).returncode == 0
            and git(
                repository,
                "-c",
                "commit.gpgsign=false",
                "commit",
                "-m",
                "pin the submodule",
                env=environment,
            ).returncode
            == 0,
            "commit the pinned submodule",
        )
        sha_c = head(repository, env=environment)
        check(
            run(["cmake", "--build", build, "-j2"], env=environment).returncode == 0,
            "a development build after pinning the submodule",
        )
        check_manifest(build, sha_c, "FALSE", "off", message="for a clean submodule")

        (repository / "pinned_dependency" / "dependency.txt").write_text(
            "dirty dependency\n", encoding="utf-8"
        )
        check(
            run(["cmake", "--build", build, "-j2"], env=environment).returncode == 0,
            "a development build with a dirty pinned submodule",
        )
        check_manifest(
            build, sha_c, "TRUE", "off", message="for a dirty pinned submodule"
        )
        check(
            run(["cmake", "--build", release, "-j2"], env=environment).returncode != 0,
            "a release build with a dirty pinned submodule fails",
        )
        check(
            git(
                repository / "pinned_dependency",
                "checkout",
                "--",
                "dependency.txt",
                env=environment,
            ).returncode
            == 0,
            "restore the pinned submodule file",
        )
        (repository / "pinned_dependency" / "scratch.tmp").write_text(
            "scratch\n", encoding="utf-8"
        )
        check(
            run(["cmake", "--build", build, "-j2"], env=environment).returncode == 0,
            "a development build with untracked submodule content",
        )
        check_manifest(
            build, sha_c, "FALSE", "off", message="for untracked submodule content"
        )
        check(
            run(["cmake", "--build", release, "-j2"], env=environment).returncode == 0,
            "a release build with untracked submodule content succeeds",
        )

        # The generator must not touch this repository's HEAD.
        check(
            head(source_root) == original_head,
            "the source repository's HEAD is unchanged",
        )

        # A release build must also re-check the identity when the source loses
        # its Git metadata after a clean configure: "unknown" is not allowed to
        # pass because the configure once saw a commit.
        ephemeral = temporary_root / "ephemeral"
        shutil.copytree(repository, ephemeral)
        ephemeral_build = temporary_root / "ephemeral-build"
        configured = configure(
            ephemeral,
            ephemeral_build,
            environment,
            ["-DIRMV_REQUIRE_CLEAN_BUILD=ON"],
        )
        check(
            configured.returncode == 0,
            "a copy of the clean repository configures a release build",
        )
        check(
            run(
                ["cmake", "--build", ephemeral_build, "-j2"], env=environment
            ).returncode
            == 0,
            "the copied clean repository builds a release",
        )
        shutil.rmtree(ephemeral / ".git")
        unknown = run(
            [
                "cmake",
                "--build",
                ephemeral_build,
                "--target",
                "shipped_probe",
                "-j2",
            ],
            env=environment,
        )
        check(
            unknown.returncode != 0,
            "a shipped tool fails once the release source loses Git",
        )
        check(
            "IRMV_REQUIRE_CLEAN_BUILD" in unknown.stdout
            and "unknown" in unknown.stdout,
            "the shipped-tool unknown-identity failure is named",
        )
        for attempt in ("first", "second"):
            result = run(["cmake", "--build", ephemeral_build, "-j2"], env=environment)
            check(
                result.returncode != 0,
                "the %s release build after losing Git fails" % attempt,
            )
            check(
                "IRMV_REQUIRE_CLEAN_BUILD" in result.stdout
                and "unknown" in result.stdout,
                "the %s unknown-identity failure is named" % attempt,
            )

        # A copied source with no .git is not a repository. It is put inside
        # the fixture repository, so Git would report that parent as the
        # toplevel and only the generator's own-repository guard yields
        # unknown. Copy outside first: copying a tree into itself would recurse.
        staged_no_git = temporary_root / "no-git-staged"
        shutil.copytree(
            repository,
            staged_no_git,
            ignore=shutil.ignore_patterns(".git"),
        )
        no_git = repository / "no-git"
        shutil.move(str(staged_no_git), str(no_git))
        parent = git(no_git, "rev-parse", "--show-toplevel", env=environment)
        check(
            parent.returncode == 0,
            "Git reports the fixture repository from the no-Git copy",
        )
        check(
            Path(parent.stdout.strip()).resolve() == repository.resolve(),
            "the no-Git copy is inside the fixture repository",
        )
        no_git_build = temporary_root / "no-git-build"
        if not configure_and_build(no_git, no_git_build, environment):
            return 1
        check(
            generated_sha(no_git_build) == "unknown",
            "a source without .git embeds unknown",
        )
        check(
            probe_sha(no_git_build) == "unknown",
            "the probe of a source without .git reports unknown",
        )
        check_manifest(
            no_git_build,
            "unknown",
            "unknown",
            "off",
            message="for a source without .git",
        )
        no_git_release = configure(
            no_git,
            temporary_root / "no-git-release",
            environment,
            ["-DIRMV_REQUIRE_CLEAN_BUILD=ON"],
        )
        check(
            no_git_release.returncode != 0
            and "IRMV_REQUIRE_CLEAN_BUILD" in no_git_release.stdout,
            "a source without .git cannot configure a release build",
        )
        check(
            head(source_root) == original_head,
            "the no-Git copy leaves this repository's HEAD unchanged",
        )
    finally:
        shutil.rmtree(temporary_root, ignore_errors=True)

    if FAILURES:
        print("%d check(s) failed" % len(FAILURES))
        return 1
    print("build_identity_test: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
