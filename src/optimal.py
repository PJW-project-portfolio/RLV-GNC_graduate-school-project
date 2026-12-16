"""Discrete LQR and input-constrained MPC for pitch tracking."""
from math import exp

import numpy as np
from scipy.signal import lfilter

from .servo import RATE, TAU

# Errors in pitch, pitch rate and actual gimbal angle. Input weight is one.
Q = np.diag([100., 16., 0.])
HORIZON = 1.5


def dynamics(gain, dt, servo=True):
    """Small-angle midpoint model about constant-rate reference motion."""
    h = exp(-dt / (2 * TAU)) if servo else 0.
    a = gain * dt
    A = np.array([[1., dt, dt*a*h/2], [0., 1., a*h], [0., 0., h*h]])
    B = np.array([dt*a*(1-h)/2, a*(1-h), 1-h*h])
    return A, B


def riccati(A, B):
    P = Q.copy()
    for _ in range(20000):
        K = (B @ P @ A) / (1 + B @ P @ B)
        updated = Q + A.T @ P @ (A - np.outer(B, K))
        if np.max(abs(updated - P)) < 1e-11:
            return updated, K
        P = updated
    raise RuntimeError("Riccati iteration did not converge")


class LQR:
    def __init__(self, gain, dt, servo=True):
        self.A, self.B = dynamics(gain, dt, servo)
        self.P, self.K = riccati(self.A, self.B)

    def command(self, x):
        return -self.K @ x


class AngleMPC(LQR):
    def __init__(self, gain, dt, limit, servo=True):
        super().__init__(gain, dt, servo)
        self.limit = limit
        n = max(1, round(HORIZON / dt))
        # Condense predicted states x_i = F x_0 + G U into the cost.
        F, G = np.eye(3), np.zeros((3, n))
        self.H, self.D = np.eye(n), np.zeros((n, 3))
        for i in range(n):
            F, G = self.A @ F, self.A @ G
            G[:, i] = self.B
            W = self.P if i == n-1 else Q
            self.H += G.T @ W @ G
            self.D += G.T @ W @ F
        self.free = -np.linalg.solve(self.H, self.D)
        self.step = 1 / np.linalg.eigvalsh(self.H)[-1]
        self.momentum = (1 - np.sqrt(self.step)) / (1 + np.sqrt(self.step))
        self.previous = np.zeros(n)

    def command(self, x):
        """Solve the box QP, applying only its first sample."""
        u = self.free @ x
        if np.max(abs(u)) > self.limit:
            d = self.D @ x
            u = self.previous.copy()
            y = u
            for i in range(1000):
                v = np.clip(y - self.step * (self.H @ y + d), -self.limit, self.limit)
                if np.max(abs(v-y)) < self.step * 1e-8:
                    u = v
                    break
                y = v + self.momentum * (v - u)
                u = v
            else:
                raise RuntimeError("MPC projected gradient did not converge")
        self.plan = u
        self.previous[:-1] = u[1:]
        self.previous[-1] = u[-1]
        return u[0]


class MPC(AngleMPC):
    """Bound the peak continuous servo rate on each held-input interval."""

    def __init__(self, gain, dt, limit, servo=True):
        super().__init__(gain, dt, limit, servo)
        self.servo = servo
        if not servo:  # Legacy experiment has an ideal actuator.
            return
        import osqp
        from scipy import sparse

        # Decision variables [u_0 ... u_N-1, delta_0 ... delta_N-1].
        # Keep auxiliary gimbal states for sparse constraints. The cost
        # already includes the eliminated states through H and D.
        n = len(self.previous)
        I = sparse.eye(n)
        Z = sparse.csc_matrix((n, n))
        lag = sparse.eye(n, k=-1)
        C = sparse.bmat([[I, Z], [I, -I],
                         [-self.B[2]*lag, I-self.A[2, 2]*lag]], format="csc")
        P = sparse.block_diag((self.H, Z), format="csc")
        # For a held command the largest speed occurs at interval start.
        self.bounds = np.repeat([limit, RATE*TAU, 0.], n)
        self.solver = osqp.OSQP()
        self.solver.setup(P=P, q=np.zeros(2*n), A=C, l=-self.bounds, u=self.bounds,
                          eps_abs=1e-10, eps_rel=1e-10, verbose=False,
                          polishing=True, max_iter=20000)
        self.plan = np.zeros(n)
        self.predicted = np.zeros(n)

    def command(self, x):
        if not self.servo:
            return super().command(x)
        n = len(self.plan)
        # If the angle-only optimum satisfies the rate bounds, reuse it.
        super().command(x)
        u = self.plan
        delta = lfilter([0., self.B[2]], [1., -self.A[2, 2]], u, zi=[x[2]])[0]
        if np.max(abs(u-delta)) > RATE*TAU:
            lo, hi = -self.bounds, self.bounds.copy()
            lo[2*n] = hi[2*n] = x[2]
            self.solver.update(q=np.r_[self.D @ x, np.zeros(n)], l=lo, u=hi)
            result = self.solver.solve(raise_error=True)
            if result.info.status != "solved":
                raise RuntimeError(result.info.status)
            u, delta = np.split(result.x, 2)
        self.plan, self.predicted = u, delta
        return float(np.clip(u[0], max(-self.limit, x[2]-RATE*TAU),
                             min(self.limit, x[2]+RATE*TAU)))
