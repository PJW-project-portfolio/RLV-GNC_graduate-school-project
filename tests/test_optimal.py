import unittest

import numpy as np

from src.optimal import AngleMPC, LQR, MPC, Q


class TestOptimal(unittest.TestCase):
    def test_terminal_cost_and_unconstrained_equivalence(self):
        lqr = LQR(1.3, .01)
        mpc = MPC(1.3, .01, np.radians(6))
        closed = lqr.A - np.outer(lqr.B, lqr.K)
        self.assertLess(max(abs(np.linalg.eigvals(closed))), 1)
        np.testing.assert_allclose(lqr.P, Q + closed.T @ lqr.P @ closed
                                   + np.outer(lqr.K, lqr.K), atol=1e-9)
        np.testing.assert_allclose(mpc.free[0], -lqr.K, atol=1e-9)

    def test_constrained_optimality(self):
        limit = np.radians(1.5)
        mpc = AngleMPC(1.3, .01, limit)
        for sign in (1, -1):
            x = sign * np.radians([1., -1., 0.])
            first = mpc.command(x)
            u = np.r_[first, mpc.previous[:-1]]
            self.assertEqual(max(abs(u)), limit)
            self.assertTrue(np.any(abs(u) < limit))
            gradient = mpc.H @ u + mpc.D @ x
            np.testing.assert_allclose(u, np.clip(u-gradient, -limit, limit), atol=2e-8)

    def test_rate_bound_over_full_horizon(self):
        from src.servo import RATE, TAU, advance
        for angle in (1.5, 6.):
            limit = np.radians(angle)
            mpc = MPC(1.3, .01, limit)
            for sign in (1, -1):
                x = sign * np.radians([1., 2., .4])
                first = mpc.command(x)
                self.assertAlmostEqual(first, x[2] - sign*RATE*TAU, places=8)
                self.assertLessEqual(max(abs(mpc.plan)), limit + 1e-9)
                actual = x[2]
                for u, delta in zip(mpc.plan, mpc.predicted):
                    self.assertAlmostEqual(actual, delta, places=7)
                    self.assertLessEqual(abs(u-delta)/TAU, RATE + 1e-7)
                    actual = advance(actual, u, limit, .01)
