"""The generated Evereiher craft must match its own checks."""
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
CRAFT = (ROOT / "craft" / "Evereiher.craft").read_text(encoding="utf-8")
CHECKS = json.loads((ROOT / "craft" / "Evereiher-checks.json").read_text(encoding="utf-8"))


def part_names():
    return [line.split("=", 1)[1].strip().rsplit("_", 1)[0]
            for line in CRAFT.splitlines() if line.strip().startswith("part =")]


def part_stage(name):
    blocks = CRAFT.split("PART\n")[1:]
    return [int(next(l.split("=")[1] for l in b.splitlines() if l.strip().startswith("istg =")))
            for b in blocks if f"part = {name}_" in b]


class Craft(unittest.TestCase):
    def test_structure(self):
        names = part_names()
        self.assertEqual(len(names), CHECKS["part_count"])
        self.assertIn("ship = Evereiher", CRAFT)
        self.assertEqual(names.count("RelayAntenna5"), 1)
        self.assertEqual(names.count("solarPanels4"), 2)
        self.assertEqual(names.count("HeatShield1"), 1)
        self.assertEqual(names.count("probeCoreHex"), 1)
        self.assertEqual(names.count("parachuteSingle"), 1)
        self.assertEqual(names.count("sensorThermometer"), 2)
        self.assertEqual(names.count("SurfAntenna"), 1)

    def test_probe_release_and_chute_are_not_staged(self):
        # The autopilot fires them; a stage must never drop the probe or open the chute.
        self.assertEqual(part_stage("Decoupler.0"), [-1])
        self.assertEqual(part_stage("parachuteSingle"), [-1])

    def test_stages(self):
        stages = {int(l.split("=")[1]) for l in CRAFT.splitlines() if l.strip().startswith("istg =")}
        self.assertEqual({s for s in stages if s >= 0}, {2, 3, 4, 5})

    def test_orbiter_has_enough_delta_v(self):
        need = sum(v for v in CHECKS["needed_m_s"].values() if isinstance(v, (int, float)))
        self.assertGreater(CHECKS["ideal_vacuum_delta_v_m_s"]["orbiter_with_probe"], 1.15 * need)


if __name__ == "__main__":
    unittest.main()
