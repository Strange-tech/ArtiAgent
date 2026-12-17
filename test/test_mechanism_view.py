"""Prescribed assembly preview independent of simulator and browser availability."""

import json
import unittest

import trimesh

from modeling.visualization import html
from synthesis.mechanism_contract import resolve_mechanisms


class MechanismView(unittest.TestCase):
    def setUp(self):
        self.plan = {"parts": {"base": "base", "screw": "screw", "lift": "lift"}}
        self.meshes = {name: trimesh.creation.box() for name in reversed(self.plan["parts"])}
        self.source = dict(
            links=dict.fromkeys(self.plan["parts"], {}),
            joints=[
                dict(name="wheel", parent="base", child="screw", type="revolute",
                     limits=[-2, 1], axis=[1, 0, 0], origin_mm=[0, 0, 0]),
                dict(name="rise", parent="base", child="lift", type="prismatic",
                     limits=[-4, 7], axis=[0, 0, 1], origin_mm=[0, 0, 0]),
            ],
        )

    def page(self, **kwargs):
        page = html(self.meshes, self.plan, self.source, **kwargs)
        self.assertNotIn("__DATA__", page)
        return json.loads(page.split('id="scene">', 1)[1].split("</script>", 1)[0])

    def test_coupled_descending_branch_and_rest(self):
        rows = [dict(wheel=1, rise=-4), {}, dict(wheel=-2, rise=7)]
        groups = resolve_mechanisms(self.source, dict(
            tests=[dict(op="coupled", args=dict(waypoints=rows))],
            mechanisms=[dict(name="lift", topology="closed_loop", driver="wheel",
                             outputs=["rise"], coupled_test=0)],
        ))
        data = self.page(mechanisms=groups, colors=["#222222", "#333333", "#444444"])
        group, = data["mechanisms"]
        self.assertEqual(group["followers"], ["rise"])
        self.assertEqual(group["waypoints"], [rows[2], dict(wheel=0, rise=0), rows[0]])
        self.assertEqual(groups[0]["waypoints"][0], rows[0])
        self.assertEqual(data["center"][2], 1.5)
        parts = {p["name"]: p for p in data["parts"]}
        self.assertEqual(parts["base"]["color"], "#222222")
        self.assertEqual(parts["lift"]["chain"][0]["name"], "rise")

    def test_no_implicit_coupling_and_safe_labels(self):
        label = "wheel</script><script>1</script>"
        self.source["joints"][0]["name"] = label
        data = self.page()
        self.assertFalse(data["mechanisms"])
        self.assertEqual(data["joints"][0]["name"], label)
        self.assertEqual(data["center"], [0, 0, 0])
