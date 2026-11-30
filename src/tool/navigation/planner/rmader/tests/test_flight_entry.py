"""Offline regression checks for RMADER's two Blocks flight cases."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from xml.etree import ElementTree

import yaml

ROOT = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(ROOT / "deployment/airsim/demos/rmader_pair"))
from flight_config import render
from mission.scoring import PairScore, obstacle_clearances


class FlightEntryTest(unittest.TestCase):
    def test_flight_roles_share_the_session_and_match_the_requested_case(self):
        with tempfile.TemporaryDirectory() as tmp:
            sessions = set()
            for case in ("crossing", "moving-obstacle"):
                output = Path(tmp) / case
                plan, settings = render(output, case, 83, None)
                services = yaml.safe_load((output / "compose.yaml").read_bytes())["services"]
                topology = json.loads((output / "topology.json").read_bytes())
                self.assertEqual(topology["ground_station"], {"required": True, "placement": "pc"})
                self.assertEqual(set(services), {"drone0", "drone1", "px4-0", "px4-1", "clock", "station"})
                self.assertEqual(len(topology["onboard_computer_vehicles"]), 2)
                session = plan["session"]
                sessions.add(session)
                for i in range(2):
                    vehicle = f"drone{i}"
                    self.assertIn(f"session:={session}", services[vehicle]["command"])
                    self.assertEqual(services[vehicle]["image"], services["station"]["image"])
                    board = services[f"px4-{i}"]["environment"]
                    self.assertEqual(board["FLIGHT_BOARD_SENSORS"], "0")
                    self.assertEqual(int(board["PX4_SYSTEM_ID"]), settings["Vehicles"][f"Drone{i}"]["VehicleSysID"])
                station = services["station"]["command"]
                self.assertEqual(station[station.index("--session") + 1], session)
                self.assertEqual("--crossing-obstacle" in station, case == "moving-obstacle")
                addresses = {s["networks"]["default"]["ipv4_address"] for s in services.values()}
                peers = ElementTree.parse(output / "fastdds.xml").findall(".//{*}address")
                self.assertEqual(len(addresses), len(services))
                self.assertEqual(addresses, {peer.text for peer in peers})
                with self.assertRaises(FileExistsError):
                    render(output, case, 83, None)
            self.assertEqual(len(sessions), 2)

    def test_intersection_between_clear_samples_fails(self):
        score = PairScore([[2, 0, 2], [-2, 0, 2]], .25, 1.)
        score.observe({"t": 1., "states": [{"p": [-2, 0, 2]}, {"p": [2, 0, 2]}]})
        with self.assertRaisesRegex(ValueError, "overlap"):
            score.observe({"t": 1.1, "states": [{"p": [2, 0, 2]}, {"p": [-2, 0, 2]}]})
        vehicles = [[0, 0, 2], [5, 0, 2]]
        margins = obstacle_clearances((vehicles, [0, -1.4, 2]), vehicles, [0, 1.4, 2])
        self.assertLess(margins[0], 0.)
        self.assertGreater(margins[1], 0.)

    def test_linux_pair_uses_private_addresses_and_disarmed_station(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "ground"
            plan, settings = render(output, "moving-obstacle", 91, None,
                                    linux_scene_image="rmader/blocks:test", ground_only=True)
            services = yaml.safe_load((output / "compose.yaml").read_bytes())["services"]
            self.assertTrue(plan["ground_only"])
            self.assertIn("--ground-only", services["station"]["command"])
            self.assertIn("--crossing-obstacle", services["station"]["command"])
            self.assertTrue(all("ports" not in s and s.get("network_mode") != "host" for s in services.values()))
            scene_ip = services["scene"]["networks"]["default"]["ipv4_address"]
            self.assertEqual(plan["scene_ip"], scene_ip)
            self.assertEqual(settings["LocalHostIp"], scene_ip)
            self.assertIn("xvfb-run", services["scene"]["entrypoint"])
            for i in range(2):
                board = services[f"px4-{i}"]
                self.assertEqual(board["environment"]["AIRSIM_HOST"], scene_ip)
                model = settings["Vehicles"][f"Drone{i}"]
                self.assertEqual(model["LocalHostIp"], scene_ip)
                self.assertEqual(model["ControlIp"], board["networks"]["default"]["ipv4_address"])


if __name__ == "__main__":
    unittest.main()
