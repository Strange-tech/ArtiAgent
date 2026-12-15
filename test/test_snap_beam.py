"""Analytical and numerical checks for one elastic arm in transverse contact."""

import json
import math
import unittest

from verification.physics.snap_beam import solve_beam


class BeamTests(unittest.TestCase):
    def solve(self, constraints, **kw):
        r = solve_beam(9., 1.3, 5., 2000., constraints, **kw)
        self.assertEqual(r["status"], "solved", r.get("reason"))
        json.dumps(r, allow_nan=False)
        return r

    def test_unloaded_and_recovery_assumption(self):
        for obstacles in ([], [(3, -1), (9, 0)]):
            r = self.solve(obstacles)
            self.assertEqual(r["contacts"], [])
            self.assertEqual(r["reaction_n"], 0.)
            self.assertEqual(r["energy_nmm"], 0.)
            self.assertEqual(r["peak_strain"], 0.)
            self.assertEqual(r["nodes"][-1], [9., 9., 0.])

    def test_linear_limit_and_root_moment(self):
        stroke = .001
        r = self.solve([(9, stroke)])
        force = 3 * (2000 * 5 * 1.3**3 / 12) * stroke / 9**3
        strain = 1.5 * 1.3 * stroke / 9**2
        self.assertAlmostEqual(r["reaction_n"] / force, 1., delta=.002)
        self.assertAlmostEqual(r["energy_nmm"] / (.5 * force * stroke), 1., delta=.002)
        self.assertAlmostEqual(r["peak_strain"] / strain, 1., delta=.002)

    def test_mesh_convergence_and_stiffening(self):
        solve = lambda n: self.solve([(9, 2.4)], elements=n)
        coarse, medium, fine = [solve(n)["reaction_n"] for n in (6, 12, 24)]
        self.assertLess(abs(fine - medium), .3 * abs(coarse - medium))
        self.assertLess(abs(medium / fine - 1), .002)
        ramp = [self.solve([(9, x)]) for x in (.1, .4, 2.4)]
        for key in ("peak_strain", "reaction_n", "energy_nmm"):
            self.assertLess(ramp[0][key], ramp[1][key])
            self.assertLess(ramp[1][key], ramp[2][key])
        self.assertGreater(medium, 24 * ramp[0]["reaction_n"])
        self.assertLess(ramp[-1]["nodes"][-1][1], 9.)

    def test_complementarity_and_virtual_work(self):
        obstacles = [(9, .45), (5, .2), (9, .4), (8, .1)]
        r = self.solve(obstacles)
        a, b = r["contacts"]
        self.assertAlmostEqual(a["s_mm"], 5.)
        self.assertAlmostEqual(b["s_mm"], 9.)
        self.assertGreater(a["force_n"], 0.)
        self.assertGreater(b["force_n"], 0.)
        self.assertAlmostEqual(r["reaction_n"], a["force_n"] + b["force_n"])
        for idx, active in [(0, b), (1, a)]:
            def energy(dt):
                points = obstacles.copy()
                s, d = points[idx]
                points[idx] = s, d + dt
                return self.solve(points)["energy_nmm"]
            derivative = (energy(1e-5) - energy(-1e-5)) / 2e-5
            self.assertAlmostEqual(active["force_n"], derivative, delta=1e-4)

    def test_infeasible_or_invalid(self):
        for bounds in [[(1., 1.)], [(0., .1)], [(10., .2)], [(9., math.nan)]]:
            r = solve_beam(9., 1.3, 5., 2000., bounds)
            self.assertEqual(r["status"], "unknown")
            self.assertNotIn("reaction_n", r)
        self.assertEqual(solve_beam(9., 0., 5., 2000., [])["status"], "unknown")
