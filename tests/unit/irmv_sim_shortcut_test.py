"""Exercise the Sim launch mode of the shared irmv command without a GPU."""

import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "tools/irmv"


def render_mode(mode):
    return (
        SOURCE.read_text()
        .replace("@IRMV_INSTALL_MODE@", mode)
        .replace("@IRMV_SERVICE_USER@", "irmv-sdk")
        .replace("@IRMV_SERVICE_GROUP@", "irmv-sdk")
        .replace("@IRMV_DEVICE_GROUP@", "irmv-devices")
        .replace("@IRMV_LAUNCH_CONFIG@", "../etc/irmv/run.json")
    )


class SimShortcutTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.prefix = self.root / "irmv-sim"
        self.bin = self.prefix / "bin"
        self.bin.mkdir(parents=True)
        config_root = self.prefix / "etc/irmv"
        config_root.mkdir(parents=True)
        self.config = config_root / "run.json"
        self.config.write_text("{}\n")
        self.simulation = config_root / "simulation.json"
        self.simulation.write_text("{}\n")
        (self.prefix / "installed.json").write_text(json.dumps({"mode": "sim"}))
        self.log = self.root / "argv.json"
        launcher = self.bin / "irmv-sdk"
        launcher.write_text(
            "#!/usr/bin/env python3\n"
            "import json, sys\n"
            "from pathlib import Path\n"
            f"Path({str(self.log)!r}).write_text(json.dumps(sys.argv[1:]))\n"
        )
        launcher.chmod(0o755)
        # The installed command shares this script with the checkout copy.
        self.installed = self.bin / "irmv"
        self.installed.write_text(render_mode("sim"))
        self.installed.chmod(0o755)

    def invoke(self, *arguments, env=None, program=None):
        environment = dict(os.environ)
        environment["IRMV_SIM_PREFIX"] = str(self.prefix)
        if env:
            environment.update(env)
        return subprocess.run(
            [str(program or SOURCE), *arguments],
            cwd=self.root,
            env=environment,
            capture_output=True,
            text=True,
            timeout=15,
        )

    def arguments(self):
        return json.loads(self.log.read_text())

    def test_start_defaults_to_installed_config_simulation_web_and_viewer(self):
        result = self.invoke("start", "--sim")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            self.arguments(),
            [
                "--config",
                str(self.config),
                "--simulation",
                str(self.simulation),
                "--web",
                "--viewer",
            ],
        )

    def test_headless_and_overrides(self):
        result = self.invoke(
            "start",
            "--sim",
            "--headless",
            "--domain",
            "7",
            "--stop-all",
            "--config",
            str(self.config),
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            self.arguments(),
            [
                "--config",
                str(self.config),
                "--simulation",
                str(self.simulation),
                "--web",
                "--domain",
                "7",
                "--stop-all",
            ],
        )
        for option in ("--no-web", "--no-viewer", "--arm-real"):
            rejected = self.invoke("start", "--sim", option)
            self.assertNotEqual(rejected.returncode, 0, option)

    def test_camera_flags_and_headless_conflict(self):
        result = self.invoke("start", "--sim", "--camera-follow", "--no-shadow")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.arguments()[-2:], ["--camera-follow", "--no-shadow"])
        conflict = self.invoke("start", "--sim", "--headless", "--camera-follow")
        self.assertNotEqual(conflict.returncode, 0)
        self.assertIn("require the viewer", conflict.stderr)

    def test_fallback_simulation_profile_and_missing_profile(self):
        self.simulation.unlink()
        installed = self.prefix / "etc/irmv/simulation/simulation.json"
        installed.parent.mkdir(parents=True)
        installed.write_text("{}\n")
        result = self.invoke("start", "--sim", "--headless")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(str(installed), self.arguments())
        installed.unlink()
        self.log.unlink()
        missing = self.invoke("start", "--sim")
        self.assertNotEqual(missing.returncode, 0)
        self.assertIn("No simulation profile", missing.stderr)
        self.assertFalse(self.log.exists())

    def test_installed_command_finds_its_prefix_without_env(self):
        environment = dict(os.environ)
        environment.pop("IRMV_SIM_PREFIX", None)
        result = subprocess.run(
            [str(self.installed), "start", "--sim", "--headless"],
            cwd=self.root,
            env=environment,
            capture_output=True,
            text=True,
            timeout=15,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.arguments()[1], str(self.config))

    def test_installed_sim_rejects_real_commands_without_touching_opt(self):
        environment = dict(os.environ)
        environment.pop("IRMV_SIM_PREFIX", None)
        environment["IRMV_PREFIX"] = str(self.prefix)
        for arguments in (
            ("start", "--arm-real"),
            ("stop",),
            ("status",),
        ):
            result = subprocess.run(
                [str(self.installed), *arguments],
                cwd=self.root,
                env=environment,
                capture_output=True,
                text=True,
                timeout=15,
            )
            self.assertNotEqual(result.returncode, 0, arguments)
            self.assertIn("Sim installation", result.stderr)
        self.assertFalse(self.log.exists())

    def test_installed_real_rejects_sim_start(self):
        real = self.bin / "irmv-real"
        real.write_text(render_mode("real"))
        real.chmod(0o755)
        environment = dict(os.environ)
        environment.pop("IRMV_SIM_PREFIX", None)
        result = subprocess.run(
            [str(real), "start", "--sim"],
            cwd=self.root,
            env=environment,
            capture_output=True,
            text=True,
            timeout=15,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Real installation", result.stderr)
        self.assertFalse(self.log.exists())

    def test_removed_commands_are_rejected(self):
        for command in ("sdk", "studio", "sim"):
            result = self.invoke(command)
            self.assertNotEqual(result.returncode, 0, command)
        self.assertFalse(self.log.exists())


if __name__ == "__main__":
    unittest.main()
