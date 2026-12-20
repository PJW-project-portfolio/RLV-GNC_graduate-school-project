import unittest

import numpy as np

from src.aero import PitchAero
from src.guidance import Guidance
from src.model import CASES, simulate


class TestPitchAero(unittest.TestCase):
    def setUp(self):
        self.g = Guidance()
        self.a = PitchAero(self.g)

    def test_ignition_and_symmetry(self):
        air = self.a.sample([0])[0]
        np.testing.assert_allclose(air[:3], [-19.26, -36.39, -280.46])
        theta = self.g.angle[0]
        loads = self.a.moments(air, theta, 0.)
        self.assertAlmostEqual(loads.sum(), -8127317.647, places=2)
        air[0] *= -1
        np.testing.assert_allclose(self.a.moments(air, -theta, 0.), -loads)

    def test_damping_and_zero_speed(self):
        air = self.a.sample([0])[0]
        air[:2] = 0.
        loads = self.a.moments(air, 0., .1)
        np.testing.assert_allclose(loads[:3], 0.)
        self.assertLess(loads[3], 0.)
        air[2] = 0.
        np.testing.assert_allclose(self.a.moments(air, .1, .1), 0.)

    def test_closed_loop(self):
        for method in ("Fixed PD", "LQR"):
            r = simulate(CASES[0], method, guidance=self.g, aero=self.a)
            self.assertEqual(r.aero_moments.shape, (3328, 4))
            self.assertAlmostEqual(r.metrics()["rms_deg"], 6.799, places=3)
            self.assertLessEqual(max(abs(r.actual)), CASES[0].limit)
            self.assertLessEqual(max(abs(np.diff(r.actual))), np.radians(.2)+1e-12)
            fine = simulate(CASES[0], method, .005, self.g, control_dt=.01, aero=self.a)
            self.assertLess(abs(fine.metrics()["rms_deg"]/r.metrics()["rms_deg"]-1), .0001)
