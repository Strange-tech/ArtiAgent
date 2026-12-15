"""A frozen operating branch and a proposed drive have different authority."""

from copy import deepcopy
import json
import math
from pathlib import Path
import unittest

from synthesis.mechanisms import resolve_mechanisms, suggest_mechanisms


EXAMPLE = Path(__file__).resolve().parents[1] / "examples/closed_loop/scissor.json"


def fixture():
    def link(z):
        return dict(visuals=[dict(bounds_mm=[[0, 0, z], [10, 10, z + 1]])])

    source = dict(
        links=dict(base=link(0), carriage=link(0), spindle=link(0), deck=link(20)),
        joints=[
            dict(name="wheel", type="revolute", parent="base", child="spindle",
                 axis=[1, 0, 0], limits=[-math.tau, math.tau]),
            dict(name="feed", type="prismatic", parent="base", child="carriage",
                 axis=[1, 0, 0], limits=[-4, 4]),
            dict(name="elevation", type="prismatic", parent="base", child="deck",
                 axis=[0, 0, 1], limits=[-3, 6]),
        ],
    )
    rows = [dict(wheel=-math.tau, feed=4, elevation=6), {},
            dict(wheel=math.tau, feed=-4, elevation=-3)]
    contract = json.loads(EXAMPLE.read_text())
    contract.update(gap_mm=[0.15, 0.85], tests=[dict(op="coupled", args=dict(waypoints=rows))])
    return source, contract


class MechanismContract(unittest.TestCase):
    def setUp(self):
        self.s, self.c = fixture()
        self.g = self.c["mechanisms"][0]
        self.rows = self.c["tests"][0]["args"]["waypoints"]

    def test_resolved_path_is_complete_and_detached(self):
        self.g.update(drive_limits=dict(max_effort=0.03, speed=1.5),
                      tolerances=dict(elevation=dict(rotation_deg=2, position_mm=0.0)))
        original = deepcopy(self.c)
        g, = resolve_mechanisms(self.s, self.c)
        self.assertEqual(g["followers"], ["feed", "elevation"])
        self.assertEqual(g["waypoints"][1], dict(wheel=0, feed=0, elevation=0))
        self.assertEqual(g["drive_limits"], self.g["drive_limits"])
        self.assertEqual(g["virtual_outputs"], ["elevation"])
        suggestion, = suggest_mechanisms(self.s, self.c)
        self.assertEqual(suggestion["state"], "declared")
        self.assertEqual(suggestion["outputs"], g["outputs"])
        g["waypoints"][0]["feed"] = 0
        g["drive_limits"]["speed"] = 100
        g["tolerances"]["elevation"]["rotation_deg"] = 300
        g["outputs"].pop()
        self.assertEqual(original, self.c)

    def test_legacy_coupled_test_never_waives_independent_drive(self):
        self.c.pop("mechanisms")
        row, = suggest_mechanisms(self.s, self.c)
        self.assertEqual(row["state"], "suggested")
        self.assertFalse(row["verified"])
        self.assertEqual(row["driver"], "wheel")
        self.assertEqual(row["lead_candidates"][0]["signed_lead_mm_per_turn"], -4)
        self.assertEqual(resolve_mechanisms(self.s, self.c), [])
        self.assertEqual(suggest_mechanisms(self.s, {}), [])

    def test_ambiguity_and_nonproportional_outputs(self):
        self.c.pop("mechanisms")
        self.rows.insert(1, dict(wheel=-math.pi, feed=1, elevation=2))
        row, = suggest_mechanisms(self.s, self.c)
        self.assertEqual(row["state"], "ambiguous")
        self.assertIsNone(row["driver"])
        self.assertCountEqual(row["driver_candidates"], ["wheel", "feed", "elevation"])
        self.rows[1].update(feed=-1, elevation=-1)
        row, = suggest_mechanisms(self.s, self.c)
        self.assertEqual(row["driver"], "wheel")
        self.assertEqual(row["lead_candidates"], [])

    def test_reversed_path_and_independent_nonmembers(self):
        self.s["joints"].append(dict(name="other", type="continuous"))
        self.rows.reverse()
        self.rows[0]["feed"] += 1e-10
        self.g["followers"] = ["elevation", "feed"]
        self.g["drive_limits"] = {"max_effort": 0.01}
        g, = resolve_mechanisms(self.s, self.c)
        self.assertEqual(g["waypoints"][0]["wheel"], math.tau)
        self.assertNotIn("other", g["followers"])

    def test_invalid_declarations(self):
        for change in (
            dict(name=""), dict(name="../m"), dict(topology="open"), dict(coupled_test=True),
            dict(coupled_test=1), dict(coupled_test=-1), dict(driver="unknown"),
            dict(driver=["wheel"]), dict(followers=["feed"]), dict(outputs=[]),
            dict(outputs=["wheel"]), dict(outputs=["feed", "feed"]),
            dict(virtual_outputs=["wheel"]), dict(outputs=["feed"]),
            dict(followers=["feed", "elevation", "wheel"]),
            dict(tolerances={"unknown": {"position_mm": 1}}),
            dict(tolerances={"feed": {"position_mm": -1}}),
            dict(tolerances={"wheel": {"rotation_deg": True}}),
            dict(tolerances={"wheel": {"rotation_rad": 2}}),
            dict(tolerances={"wheel": {}}), dict(drive_limits={}),
            dict(drive_limits={"max_effort": 0}), dict(drive_limits={"speed": math.inf}),
            dict(drive_limits={"rpm": 5}), dict(waypoints=self.rows), dict(verified=True),
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                resolve_mechanisms(self.s, dict(self.c, mechanisms=[{**self.g, **change}]))
        for duplicate in (self.g, dict(self.g, name="second")):
            with self.assertRaises(ValueError):
                resolve_mechanisms(self.s, dict(self.c, mechanisms=[self.g, duplicate]))
        for values in (None, {}, [None], [True]):
            with self.assertRaises(ValueError):
                resolve_mechanisms(self.s, dict(self.c, mechanisms=values))

    def test_missing_samples_and_invalid_units(self):
        for change in (dict(feed=-4.1), dict(feed=-3.99), dict(wheel=360),
                       dict(feed=math.nan), dict(feed=False), dict(wheel=[1, 2]),
                       dict(other=0)):
            c = deepcopy(self.c)
            c["tests"][0]["args"]["waypoints"][-1].update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                resolve_mechanisms(self.s, c)
        self.rows.pop(1)
        with self.assertRaisesRegex(ValueError, "rest pose"):
            resolve_mechanisms(self.s, self.c)
        self.rows.insert(1, dict(wheel=0, elevation=0))
        with self.assertRaisesRegex(ValueError, "Missing sample"):
            resolve_mechanisms(self.s, self.c)
        self.rows[1]["feed"] = 0
        self.rows.insert(1, {})
        with self.assertRaisesRegex(ValueError, "monotone"):
            resolve_mechanisms(self.s, self.c)

    def test_unsupported_source_and_test(self):
        for kind in ("continuous", "fixed", "spherical"):
            self.s["joints"][0]["type"] = kind
            with self.assertRaisesRegex(ValueError, "bounded"):
                resolve_mechanisms(self.s, self.c)
            hint, = suggest_mechanisms(self.s, dict(self.c, mechanisms=[]))
            self.assertEqual(hint["state"], "unsupported")
        self.c["tests"][0]["op"] = "play"
        with self.assertRaisesRegex(ValueError, "coupled"):
            resolve_mechanisms(self.s, self.c)

    def test_virtual_output_cannot_hide_a_direct_interface(self):
        self.g["virtual_outputs"] = ["feed"]
        with self.assertRaisesRegex(ValueError, "direct interface"):
            resolve_mechanisms(self.s, self.c)
        self.s["links"]["carriage"].clear()
        with self.assertRaisesRegex(ValueError, "source bounds"):
            resolve_mechanisms(self.s, self.c)
