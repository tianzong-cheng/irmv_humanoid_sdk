"""Exercise the manual robot shortcuts without privileges, services or CAN."""

import subprocess
import tempfile
import unittest
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "tools/irmv"


class ShortcutTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.prefix = self.root / "robot"
        self.bin = self.prefix / "bin"
        self.bin.mkdir(parents=True)
        self.config = self.prefix / "etc/irmv/run.json"
        self.config.parent.mkdir(parents=True)
        self.config.touch()
        for name in ("irmv-sdk", "irmv_experiment_web"):
            (self.bin / name).touch(mode=0o755)
        self.ns = self.root / "irmv-dds"
        self.ns.touch()
        self.env = {
            "PATH": f"{self.root}:/usr/bin:/bin",
            "IRMV_PREFIX": str(self.prefix),
            "XDG_CONFIG_HOME": str(self.root / "settings"),
        }
        # Substitute only the location of the namespace in the test copy.
        self.script = self.root / "irmv"
        self.script.write_text(
            SOURCE.read_text().replace("/run/netns/irmv-dds", str(self.ns))
        )
        self.script.chmod(0o755)
        self.log = self.root / "calls"
        self.log.touch()
        self.mock("python3", 'echo "$*" >probe; exit 0')
        self.mock("curl", "exit 0")
        self.mock("sleep", "exit 0")
        self.mock(
            "systemctl",
            """
            case "$1" in
                show) if test -f "$5"; then echo active; else echo inactive; fi ;;
                is-active) test -f "${3:-$2}" ;;
                *) exit 2 ;;
            esac
        """,
        )
        self.mock(
            "sudo",
            """
            echo "$*" >>calls
            case "$1" in
                */irmv-can-netns) exit "${CAN_STATUS:-0}" ;;
                systemd-run) touch "${2#--unit=}.service" ;;
                systemctl) test "$3" != "${FAIL_STOP:-}" || exit 1
                           rm -f "$3" ;;
                *) exit 2 ;;
            esac
        """,
        )

    def mock(self, name, body):
        path = self.root / name
        path.write_text("#!/bin/sh\n" + body)
        path.chmod(0o755)

    def invoke(self, *args, success=True):
        result = subprocess.run(
            [self.script, *args],
            cwd=self.root,
            env=self.env,
            text=True,
            capture_output=True,
            timeout=5,
        )
        self.assertEqual(result.returncode == 0, success, result.stderr)
        return result.stdout

    def test_authorization_and_namespace(self):
        for args in (
            ("sdk",),
            ("start",),
            ("sdk", "--arm-real", "extra"),
            ("stop", "extra"),
        ):
            self.invoke(*args, success=False)
        self.ns.unlink()
        self.invoke("start", "--arm-real", success=False)
        self.assertEqual(self.log.read_text(), "")

    def test_socketcan_unavailable(self):
        self.mock("python3", "exit 1")
        self.invoke("start", "--arm-real", success=False)
        self.invoke("sdk", "--arm-real", success=False)
        self.assertEqual(self.log.read_text(), "")
        self.invoke("studio")

    def test_start_reuse_and_stop(self):
        self.invoke("start", "--arm-real")
        self.assertIn("socket.CAN_RAW", (self.root / "probe").read_text())
        self.invoke("studio")
        self.invoke("sdk", "--arm-real", success=False)
        self.invoke("stop")
        self.invoke("stop")
        studio, sdk, stop_sdk, stop_studio = self.log.read_text().splitlines()
        self.assertIn(f"{self.bin}/irmv_experiment_web --robot", studio)
        self.assertNotIn("BindReadOnlyPaths", studio)
        self.assertIn(f"{self.bin}/irmv-sdk --config {self.config}", sdk)
        self.assertIn(f"NetworkNamespacePath={self.ns}", sdk)
        self.assertIn(f"--require-network-namespace {self.ns}", sdk)
        self.assertIn("--arm-real --web --stop-all --locomotion-source none", sdk)
        self.assertEqual(stop_sdk, "systemctl stop irmv-sdk-real.service")
        self.assertEqual(stop_studio, "systemctl stop irmv-studio.service")

    def pin_adapters(self):
        (self.bin / "irmv-can-netns").touch(mode=0o755)
        file = self.root / "settings/irmv/can-adapters"
        file.parent.mkdir(parents=True)
        file.write_text("ABCDEF01\n12345678\n")
        return file

    def test_restore_before_sdk_only(self):
        self.pin_adapters()
        custom = self.root / "custom.json"
        custom.touch()
        self.env["IRMV_CONFIG"] = str(custom)
        self.invoke("studio")
        self.invoke("start", "--arm-real")
        self.invoke("sdk", "--arm-real", success=False)
        studio, restore, sdk = self.log.read_text().splitlines()
        self.assertIn("--unit=irmv-studio", studio)
        self.assertEqual(
            restore,
            f"{self.bin}/irmv-can-netns apply --config {custom} "
            "--adapters ABCDEF01 12345678",
        )
        self.assertIn(f"--config {custom}", sdk)

    def test_restore_failure_blocks_sdk(self):
        file = self.pin_adapters()
        self.env["CAN_STATUS"] = "1"
        self.invoke("sdk", "--arm-real", success=False)
        self.assertIn("irmv-can-netns apply", self.log.read_text())
        self.assertNotIn("systemd-run", self.log.read_text())
        self.log.write_text("")
        for contents in ("", "not-an-id", "ABCDEF01\n--config"):
            file.write_text(contents)
            self.invoke("sdk", "--arm-real", success=False)
        self.assertEqual(self.log.read_text(), "")

    def test_optional_studio_files(self):
        light = self.root / "light"
        description = self.prefix / "share/irmv/robot_description"
        for folder in (light, description):
            (folder / "meshes").mkdir(parents=True)
            (folder / "irmv_v3_fixed_neck.urdf").write_text("same robot")
        (description / "meshes/torso.stl").write_bytes(b"original")
        self.env["IRMV_STUDIO_LIGHT_DIR"] = str(light)
        self.invoke("studio", success=False)
        self.assertEqual(self.log.read_text(), "")
        (light / "meshes/torso.stl").write_bytes(b"light")
        self.invoke("studio")
        self.assertIn(
            f"BindReadOnlyPaths={light}/meshes:{description}/meshes",
            self.log.read_text(),
        )

    def test_sdk_stop_failure_keeps_studio(self):
        self.env["FAIL_STOP"] = "irmv-sdk-real.service"
        (self.root / "irmv-sdk-real.service").touch()
        (self.root / "irmv-studio.service").touch()
        self.invoke("stop", success=False)
        self.assertEqual(self.log.read_text(), "systemctl stop irmv-sdk-real.service\n")

    def test_unresponsive_studio_blocks_start(self):
        self.mock("curl", "exit 1")
        self.invoke("start", "--arm-real", success=False)
        self.assertNotIn("--arm-real", self.log.read_text())


if __name__ == "__main__":
    unittest.main()
