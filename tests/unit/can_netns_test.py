"""No root, netlink writes or hardware. Exercise both sides of the transfer."""

import fcntl
import json
import os
import struct
import sys
import tempfile
import unittest
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))

import can_netns as can  # noqa: E402
import irmv_sdk  # noqa: E402


class LinkCommandTest(unittest.TestCase):
    def test_health_passively_counts_driver_errors_by_interface(self):
        with patch.object(can.socket, "socket") as factory:
            listener = factory.return_value.__enter__.return_value
            flag = can.socket.CAN_ERR_FLAG
            listener.recvfrom.side_effect = [
                (struct.pack("=I", flag | 0x20), ("can4",)),
                (struct.pack("=I", flag | 0x40), ("can4",)),
                (struct.pack("=I", flag | 0x20), ("can3",)),
                (struct.pack("=I", 0x20), ("can0",)),
                TimeoutError(),
            ]
            self.assertEqual(can.observe_errors(3), {"can4": (1, 1), "can3": (1, 0)})
            listener.bind.assert_called_once_with(("",))
            listener.send.assert_not_called()
            listener.sendto.assert_not_called()

    def test_move_commands(self):
        with patch.object(can.subprocess, "run") as execute:
            can.move("can0", False)
            can.move("can0", True)
        host = [can.IP, "link", "set", "dev", "can0"]
        target = [can.IP, "-n", "irmv-dds", "link", "set", "dev", "can0"]
        self.assertEqual(
            [call.args[0] for call in execute.call_args_list],
            [
                [*host, "down"],
                [*host, "netns", "irmv-dds"],
                [*target, "down"],
                [*target, "netns", "1"],
            ],
        )


class CanNamespaceTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.config = self.root / "run.json"
        self.config.write_text('{"dds":{"interface":"lo"},"robot_instance":"i.json"}')
        self.buses = {
            "can0": {"device_index": 0, "channel": 0},
            "can1": {"device_index": 0, "channel": 1},
        }
        (self.root / "i.json").write_text(
            json.dumps(dict(schema_version=1, robot_model="m.json", buses=self.buses))
        )
        (self.root / "m.json").write_text(
            json.dumps(dict(buses=[dict(name=n, device_type=41) for n in self.buses]))
        )
        self.expected, self.locks = can.assignments(self.config, ["FFFFFFF0"])
        self.host = {n: {"id": identity} for n, identity in self.expected.items()}
        self.host["can5"] = {"id": ["FFFFFFF2", 1]}
        self.host["eth0"] = {"id": None}
        self.target = {"lo": {"type": "772", "up": True, "id": None}}
        self.moves = []
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(can, "inventory", return_value=self.host))
        self.stack.enter_context(
            patch.object(can, "target_inventory", return_value=self.target)
        )
        self.stack.enter_context(patch.object(can, "move", side_effect=self.move))

    def move(self, name, release):
        self.moves.append((name, release))
        source, dest = (self.target, self.host) if release else (self.host, self.target)
        dest[name] = source.pop(name)

    def test_assign_repeat_release(self):
        self.assertEqual(self.locks, ["can-41-0.lock"])
        can.transfer(self.expected, False)
        can.transfer(self.expected, False)
        self.assertEqual(self.moves, [("can0", False), ("can1", False)])
        self.assertEqual(set(self.host), {"can5", "eth0"})
        can.transfer(self.expected, True)
        self.assertEqual(set(self.target), {"lo"})
        self.assertEqual(set(self.host), {"can0", "can1", "can5", "eth0"})

    def test_preflight_before_any_move(self):
        for bad in (None, ["FFFFFFF1", 1], ["FFFFFFF0", 0]):
            self.host["can1"] = {"id": bad}
            with self.assertRaises(ValueError):
                can.transfer(self.expected, False)
        del self.host["can1"]
        with self.assertRaises(ValueError):
            can.transfer(self.expected, False)
        self.assertFalse(self.moves)

    def test_unexpected_namespace_link(self):
        self.target["eth1"] = {"id": None}
        with self.assertRaisesRegex(ValueError, "unexpected"):
            can.transfer(self.expected, False)
        self.assertFalse(self.moves)

    def test_partial_failure_rolls_back_only_changes(self):
        def fail_second(name, release):
            if name == "can1":
                raise OSError("busy")
            self.move(name, release)

        can.move.side_effect = fail_second
        with self.assertRaisesRegex(OSError, "busy"):
            can.transfer(self.expected, False)
        self.assertEqual(self.moves, [("can0", False), ("can0", True)])
        self.assertEqual(set(self.target), {"lo"})

    def test_busy_device(self):
        with (self.root / self.locks[0]).open("w") as held:
            os.fchmod(held.fileno(), 0o600)
            fcntl.flock(held, fcntl.LOCK_EX)
            with self.assertRaisesRegex(ValueError, "in use"):
                can.acquire_locks(self.stack, self.locks, os.getuid(), self.root)

    def test_reject_duplicate_or_unprogrammed_adapter(self):
        for ids in (["FFFFFFFF"], ["FFFFFFF0", "FFFFFFF0"], ["bad"]):
            with self.assertRaises(ValueError):
                can.assignments(self.config, ids)

    def test_launcher_requires_isolated_physical_can_and_loopback_dds(self):
        run = {"dds": {"interface": "lo"}}
        unit = {"buses": self.buses}
        links = [dict(ifname="lo", flags=["UP"], link_type="loopback")]
        links.extend(
            dict(ifname=name, link_type="can", linkinfo=dict(info_kind="can"))
            for name in self.buses
        )
        irmv_sdk.check_robot_links(run, unit, links)
        for bad in (links[:-1], links + [{"ifname": "eth0"}]):
            with self.assertRaises(ValueError):
                irmv_sdk.check_robot_links(run, unit, bad)
        links[1]["linkinfo"]["info_kind"] = "vcan"
        with self.assertRaisesRegex(ValueError, "physical"):
            irmv_sdk.check_robot_links(run, unit, links)
        run["dds"]["interface"] = "eth0"
        with self.assertRaisesRegex(ValueError, "DDS"):
            irmv_sdk.check_robot_links(run, unit, links)


if __name__ == "__main__":
    unittest.main()
