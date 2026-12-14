import unittest

import numpy as np

from src.model import CASES, CONTROLLERS, reference, simulate


class TestTracking(unittest.TestCase):
    def test_reference(self):
        angle, rate = reference(np.array([0, 2, 4, 6, 12]))
        np.testing.assert_allclose(np.rad2deg(angle), [12, 12, 6, 0, 0])
        np.testing.assert_allclose(np.rad2deg(rate), [0, 0, -5.625, 0, 0])

    def test_actuation_and_metrics(self):
        for case in CASES:
            for method in CONTROLLERS:
                r = simulate(case, method)
                m = r.metrics()
                np.testing.assert_allclose(r.actual, np.clip(r.command, -case.limit, case.limit))
                self.assertAlmostEqual(m['sat_fraction'], np.mean(abs(r.actual) == case.limit))
                self.assertEqual(m['sat_s'] > 0, case.name == 'limited')
                self.assertLessEqual(m['rms_deg'], m['peak_deg'])
                self.assertAlmostEqual(m['rms_deg']**2,
                    np.mean((r.error[:-1]**2 + r.error[1:]**2)/2))
                self.assertTrue(np.all(r.error[:201] == 0))

    def test_step_refinement(self):
        for case in CASES:
            for method in CONTROLLERS:
                coarse, fine = [simulate(case, method, dt).metrics() for dt in (.01, .005)]
                self.assertLess(abs(coarse['rms_deg']/fine['rms_deg'] - 1), .01)

    def test_nominal_comparison(self):
        fixed, scheduled = [simulate(CASES[0], c) for c in CONTROLLERS]
        self.assertLess(scheduled.metrics()['rms_deg'], fixed.metrics()['rms_deg'])
        self.assertLess(abs(scheduled.error[-1]), .001)
