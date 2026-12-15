"""Pure and dry-run tests for the SDK installer."""

from __future__ import annotations

import json
import re
import shutil
import sys
import tempfile
import unittest
from argparse import Namespace
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from irmv_deploy import flows, layout  # noqa: E402
from irmv_deploy.runner import Runner  # noqa: E402


class UsbIdTest(unittest.TestCase):
    def test_parse_usb_id_lowercases_and_splits(self):
        self.assertEqual(layout.parse_usb_id("04D8:0053"), ("04d8", "0053"))

    def test_parse_usb_id_rejects_short_or_non_hex(self):
        for value in ("4d8:0053", "04d8-0053", "04d8:053", "zzzz:0053", ""):
            with self.subTest(value=value):
                with self.assertRaises(layout.LayoutError):
                    layout.parse_usb_id(value)

    def test_detect_usb_ids_uses_the_attached_candidate(self):
        listing = (
            "Bus 003 Device 014: ID 04d8:0053 Microchip Technology\n"
            "Bus 001 Device 002: ID 1a86:55d4 QinHeng Electronics\n"
        )
        self.assertEqual(
            layout.detect_usb_ids(
                listing,
                ("04d8:0053", "2e88:4603"),
                ("1a86:55d4",),
            ),
            ("04d8:0053", "1a86:55d4"),
        )

    def test_detect_usb_ids_requires_a_unique_match(self):
        listing = (
            "Bus 003 Device 014: ID 04d8:0053 Microchip\n"
            "Bus 003 Device 015: ID 2e88:4603 Vendor\n"
        )
        with self.assertRaises(layout.LayoutError):
            layout.detect_usb_ids(listing, ("04d8:0053", "2e88:4603"), ("1a86:55d4",))


class PresetTest(unittest.TestCase):
    def test_modes_map_to_configure_presets(self):
        self.assertEqual(flows._preset("real"), "robot")
        self.assertEqual(flows._preset("sim"), "sim")

    def test_stale_compiler_cache_is_repaired_without_dropping_the_cache(self):
        with tempfile.TemporaryDirectory() as directory:
            build = Path(directory)
            (build / "CMakeCache.txt").write_text(
                "CMAKE_CXX_COMPILER:FILEPATH=/missing/g++\n"
                "CMAKE_C_COMPILER:FILEPATH=/missing/gcc\n"
                "IRMV_ONNXRUNTIME_PREFIX:FILEPATH=/opt/onnx\n",
                encoding="utf-8",
            )
            arguments = flows._stale_cache_arguments(
                build, "/usr/bin/c++", "/usr/bin/cc"
            )
            self.assertIn("-DCMAKE_CXX_COMPILER=/usr/bin/c++", arguments)
            self.assertIn("-DCMAKE_C_COMPILER=/usr/bin/cc", arguments)
            self.assertFalse(any(arg.startswith("-U") for arg in arguments))

    def test_stale_toolchain_cache_is_removed(self):
        with tempfile.TemporaryDirectory() as directory:
            build = Path(directory)
            (build / "CMakeCache.txt").write_text(
                "CMAKE_TOOLCHAIN_FILE:FILEPATH=/missing/toolchain.cmake\n",
                encoding="utf-8",
            )
            self.assertEqual(
                flows._stale_cache_arguments(build, "/usr/bin/c++", "/usr/bin/cc"),
                ["-U", "CMAKE_TOOLCHAIN_FILE"],
            )

    def test_configure_arguments_can_start_from_a_fresh_cache(self):
        command = flows._configure_arguments("robot", Path("/tmp/irmv-build"), True)
        self.assertEqual(
            command,
            [
                "cmake",
                "--preset",
                "robot",
                "--fresh",
                "-B",
                "/tmp/irmv-build",
            ],
        )


class BuildIdTest(unittest.TestCase):
    def test_build_id_is_sanitized_and_stable(self):
        now = datetime(2026, 12, 7, 12, 34, 56, tzinfo=timezone.utc)
        first = layout.build_id("feature/one two", now)
        second = layout.build_id("feature/one two", now)
        self.assertEqual(first, second)
        self.assertEqual(first, "feature-one-20261207T123456Z")
        self.assertNotIn("/", first)
        self.assertNotIn(" ", first)


class OperatorFileTest(unittest.TestCase):
    def test_new_package_files_win_and_package_owned_old_files_are_skipped(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            old = root / "old"
            new = root / "new"
            (old / "etc/irmv/fake").mkdir(parents=True)
            (old / "etc/irmv/run.json").write_text("{}", encoding="utf-8")
            (old / "share/irmv/bench-assets").mkdir(parents=True)
            (old / "share/irmv/bench-assets/robot.stl").write_text(
                "mesh", encoding="utf-8"
            )
            (old / "share/irmv/README.md").write_text("old", encoding="utf-8")
            (old / "bin/__pycache__").mkdir(parents=True)
            (old / "bin/__pycache__/console.pyc").write_text("cache", encoding="utf-8")
            (new / "etc/irmv/fake").mkdir(parents=True)
            (new / "etc/irmv/fake/run.json").write_text("{}", encoding="utf-8")
            (new / "share/irmv").mkdir(parents=True)
            (new / "share/irmv/README.md").write_text("new", encoding="utf-8")
            layout.write_manifest(
                old,
                {"files": ["share/irmv/README.md"], "created": "2026-01-01"},
            )
            selected = layout.operator_files(old, new)
            self.assertIn("etc/irmv/run.json", selected)
            self.assertIn("share/irmv/bench-assets/robot.stl", selected)
            self.assertNotIn("share/irmv/README.md", selected)
            self.assertNotIn("etc/irmv/fake/run.json", selected)
            self.assertNotIn("bin/__pycache__/console.pyc", selected)

    def test_copy_operator_files_copies_content(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            old = root / "old"
            new = root / "new"
            (old / "etc/irmv").mkdir(parents=True)
            (old / "etc/irmv/run.json").write_text("real", encoding="utf-8")
            new.mkdir()
            copied = layout.copy_operator_files(old, new)
            self.assertEqual(copied, ["etc/irmv/run.json"])
            self.assertEqual(
                (new / "etc/irmv/run.json").read_text(encoding="utf-8"), "real"
            )


class ConfigAssetTest(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.root = Path(workspace.name)
        self.source = self.root / "source"
        self.config = self.source / "config/irmv_lower"
        shutil.copytree(ROOT / "config/irmv_lower", self.config)
        self.version = self.root / "version"
        self.urdf = Path("share/irmv/robot_description/urdf/irmv_v3.urdf")
        run_path = self.config / "run.json"
        run = json.loads(run_path.read_text(encoding="utf-8"))
        policy_ref = "../../models/fixture.onnx"
        run["application"]["policy"]["model_path"] = policy_ref
        run_path.write_text(json.dumps(run), encoding="utf-8")
        self.onnx = (self.config / policy_ref).resolve()
        self.onnx.parent.mkdir()
        self.args = Namespace(config_dir=self.config)

    def test_installed_references_resolve_without_source_checkout(self):
        config_files = ("run.json", "model.json")
        originals = {name: (self.config / name).read_bytes() for name in config_files}
        self.onnx.write_bytes(b"operator policy")
        self.onnx.chmod(0o600)
        (self.version / self.urdf).parent.mkdir(parents=True)
        (self.version / self.urdf).write_bytes(b"packaged URDF")
        flows._migrate_config(self.args, self.source, self.version, None)

        for name, original in originals.items():
            self.assertEqual((self.config / name).read_bytes(), original)
        shutil.rmtree(self.source)
        upgraded = self.root / "upgraded"
        (upgraded / self.urdf).parent.mkdir(parents=True)
        (upgraded / self.urdf).write_bytes(b"updated packaged URDF")
        flows._migrate_config(Namespace(), self.source, upgraded, self.version)

        for version, urdf_bytes in (
            (self.version, b"packaged URDF"),
            (upgraded, b"updated packaged URDF"),
        ):
            with self.subTest(version=version.name):
                config_root = version / "etc/irmv"
                run = json.loads((config_root / "run.json").read_bytes())
                model = json.loads((config_root / "model.json").read_bytes())
                policy_ref = run["application"]["policy"]["model_path"]
                policy = (config_root / policy_ref).resolve()
                urdf = (config_root / model["urdf_path"]).resolve()
                self.assertEqual(policy, version / "share/irmv/policy" / self.onnx.name)
                self.assertEqual(policy.read_bytes(), b"operator policy")
                self.assertEqual(policy.stat().st_mode & 0o777, 0o644)
                self.assertEqual(urdf, version / self.urdf)
                self.assertEqual(urdf.read_bytes(), urdf_bytes)

    def test_fixed_neck_description_stays_beside_its_meshes(self):
        self.onnx.write_bytes(b"operator policy")
        model_path = self.config / "model.json"
        model = json.loads(model_path.read_bytes())
        name = "irmv_v3_fixed_neck.urdf"
        model["urdf_path"] = f"../../deps/irmv-humanoid-v3-description/{name}"
        model_path.write_text(json.dumps(model), encoding="utf-8")
        target = self.version / "share/irmv/robot_description" / name
        target.parent.mkdir(parents=True)
        target.write_bytes(b"fixed neck")
        flows._migrate_config(self.args, self.source, self.version, None)
        root = self.version / "etc/irmv"
        installed = json.loads((root / "model.json").read_bytes())
        self.assertEqual((root / installed["urdf_path"]).resolve(), target)

    def test_missing_policy_is_reported_during_preflight(self):
        with self.assertRaisesRegex(layout.LayoutError, re.escape(str(self.onnx))):
            layout.check_config_dir(self.config)

    def test_missing_packaged_description_blocks_install(self):
        self.onnx.write_bytes(b"operator policy")
        with self.assertRaisesRegex(
            layout.LayoutError, "did not install the robot description"
        ):
            flows._migrate_config(self.args, self.source, self.version, None)


class SubmoduleOptionTest(unittest.TestCase):
    def test_skip_submodules_is_shared_by_both_modes(self):
        from install_sdk import build_parser

        parser = build_parser()
        for mode in ("real", "sim"):
            args = parser.parse_args([mode, "--skip-submodules"])
            self.assertTrue(args.skip_submodules)

    def test_sim_submodule_url_is_parsed_from_gitmodules(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)
            (source / ".gitmodules").write_text(
                '[submodule "deps/irmv_control"]\n'
                "\tpath = deps/irmv_control\n"
                "\turl = git@example:control.git\n"
                '[submodule "deps/irmv-humanoid-v3-description"]\n'
                "\tpath = deps/irmv-humanoid-v3-description\n"
                "\turl = git@example:description.git\n",
                encoding="utf-8",
            )
            self.assertEqual(
                flows._submodule_url(source, flows.DESCRIPTION_SUBMODULE),
                "git@example:description.git",
            )
            self.assertIsNone(flows._submodule_url(source, "deps/missing"))


class LinkTest(unittest.TestCase):
    def test_default_link_can_be_disabled_or_overridden(self):
        self.assertEqual(flows._link_path(Namespace()), Path.home() / ".local/bin/irmv")
        self.assertIsNone(flows._link_path(Namespace(no_link=True)))
        self.assertEqual(
            flows._link_path(Namespace(link="~/bin/irmv")),
            Path("~/bin/irmv").expanduser().absolute(),
        )

    def test_existing_regular_file_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            link = Path(directory) / "irmv"
            flows._check_link_path(link)
            link.write_text("user file", encoding="utf-8")
            with self.assertRaisesRegex(layout.LayoutError, "not a symlink"):
                flows._check_link_path(link)
            link.unlink()
            link.symlink_to("/opt/irmv/bin/irmv")
            flows._check_link_path(link)

    def test_link_launcher_creates_symlink(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            prefix = root / "prefix"
            (prefix / "bin").mkdir(parents=True)
            (prefix / "bin/irmv").write_text("#!/bin/sh\n", encoding="utf-8")
            link = root / "dotlocal/bin/irmv"
            flows._link_launcher(
                Runner(verbose=False), Namespace(link=str(link)), prefix
            )
            self.assertTrue(link.is_symlink())
            self.assertEqual(link.resolve(), (prefix / "bin/irmv").resolve())


class ManifestTest(unittest.TestCase):
    def test_manifest_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            version = Path(directory)
            layout.write_manifest(version, {"created": "2026-12-07", "files": ["a"]})
            document = layout.read_manifest(version)
            self.assertEqual(document["schema"], layout.MANIFEST_SCHEMA)
            self.assertEqual(document["files"], ["a"])

    def test_prune_keeps_the_requested_number_and_the_current_version(self):
        with tempfile.TemporaryDirectory() as directory:
            versions = Path(directory)
            for index in range(4):
                version = versions / f"v{index}"
                version.mkdir()
                layout.write_manifest(
                    version, {"created": f"2026-12-0{index + 1}", "files": []}
                )
            current = versions / "v0"
            removed = layout.prune_versions(
                Runner(dry_run=True), versions, 2, current, sudo=False
            )
            self.assertEqual({path.name for path in removed}, {"v1"})


class RunnerTest(unittest.TestCase):
    def test_dry_run_records_sudo_and_does_not_spawn(self):
        runner = Runner(dry_run=True)
        result = runner.run(["true", "--flag"], sudo=True)
        self.assertEqual(result.returncode, 0)
        self.assertEqual(len(runner.commands), 1)
        self.assertEqual(runner.commands[0][-2:], ["true", "--flag"])

    def test_capture_returns_stdout(self):
        result = Runner().capture(["printf", "hello"])
        self.assertEqual(result, "hello")

    def test_check_false_does_not_raise(self):
        result = Runner().run(["false"], check=False)
        self.assertNotEqual(result.returncode, 0)


if __name__ == "__main__":
    unittest.main()
