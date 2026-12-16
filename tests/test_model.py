import unittest

import numpy as np

from src.model import CASES, CONTROLLERS, PD_CONTROLLERS, reference, simulate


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
                np.testing.assert_allclose(r.actual[1:], np.clip(r.command, -case.limit, case.limit))
                self.assertAlmostEqual(m['sat_fraction'], np.mean(abs(r.actual[1:]) == case.limit))
                self.assertEqual(m['sat_s'] > 0, case.name == 'limited')
                self.assertLessEqual(m['rms_deg'], m['peak_deg'])
                self.assertAlmostEqual(m['rms_deg']**2,
                    np.mean((r.error[:-1]**2 + r.error[1:]**2)/2))
                self.assertTrue(np.all(r.error[:201] == 0))

    def test_step_refinement(self):
        for case in CASES:
            for method in CONTROLLERS:
                coarse, fine = [simulate(case, method, dt, control_dt=None if method in PD_CONTROLLERS else .01).metrics() for dt in (.01, .005)]
                self.assertLess(abs(coarse['rms_deg']/fine['rms_deg'] - 1), .01)

    def test_nominal_comparison(self):
        fixed, scheduled = [simulate(CASES[0], c) for c in PD_CONTROLLERS]
        self.assertLess(scheduled.metrics()['rms_deg'], fixed.metrics()['rms_deg'])
        self.assertLess(abs(scheduled.error[-1]), .001)

    def test_project3_history(self):
        from src.guidance import Guidance
        g = Guidance()
        self.assertAlmostEqual(g.duration, 33.28)
        np.testing.assert_allclose(np.diff(g.time), .02)
        self.assertAlmostEqual(np.rad2deg(g.angle[0]), 24.401266, places=5)
        self.assertAlmostEqual(np.rad2deg(g.angle[-1]), -3.829075, places=5)
        self.assertAlmostEqual(g.arm[0], 13.1926914329)
        self.assertAlmostEqual(g.inertia[0], 6488832.6702)
        np.testing.assert_allclose(g.authority(g.time), g.thrust*g.arm/g.inertia)
        for case in CASES:
            for method in CONTROLLERS:
                r = simulate(case, method, guidance=g)
                np.testing.assert_allclose(r.target[::2], g.angle, atol=1e-12)
                m = r.metrics()
                self.assertAlmostEqual(m['sat_s'] / g.duration, m['sat_fraction'])
                self.assertLessEqual(np.max(abs(r.actual)), case.limit)
                self.assertLessEqual(np.max(abs(np.diff(r.actual))), np.radians(20)*.01 + 1e-12)
                # Hold rate-constrained commands for the same period when
                # refining integration. Faster updates change peak/mean speed.
                period = .01 if method == "MPC" else .005
                if method == "MPC":
                    from src.servo import RATE, TAU
                    self.assertLessEqual(max(abs(r.command-r.actual[:-1])), RATE*TAU + 1e-12)
                fine = simulate(case, method, .005, g, control_dt=period).metrics()
                self.assertLess(abs(m['rms_deg']/fine['rms_deg'] - 1), .01)

    def test_team3_servo(self):
        from src.servo import advance
        limit = np.radians(6)
        self.assertAlmostEqual(np.rad2deg(advance(0, 2*limit, limit, .1)), 2)
        # After 0.25 s at the rate limit, one time constant leaves 1/e degree.
        self.assertAlmostEqual(np.rad2deg(advance(0, limit, limit, .30)), 6-1/np.e)
        self.assertAlmostEqual(np.rad2deg(advance(limit, -limit, limit, .1)), 4)
