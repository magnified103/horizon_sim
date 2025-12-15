import numpy as np
from scipy.integrate import solve_ivp

from horizon_sim.body import Body
from horizon_sim.components import RigidBodyComponent, TransformComponent


class PhysicsModel:
    pass


class WorldState:
    def __init__(self, t: float, bodies: list[Body]):
        self.t: float = t
        self.bodies: list[Body] = bodies


class OdeResult:
    def __init__(self, t: np.ndarray, y: np.ndarray):
        self.t = t
        self.y = y


def RK4(t, y, func, h, args):
    k1 = func(t, y, *args)
    k2 = func(t + h / 2, y + h / 2 * k1, *args)
    k3 = func(t + h / 2, y + h / 2 * k2, *args)
    k4 = func(t + h, y + h * k3, *args)
    return y + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4)


def Euler(t, y, func, h, args):
    return y + h * func(t, y, *args)



def manual_solve_ivp(func, t_span, y0, method, args=(), t_eval=None):
    t0, tn = t_span
    if t_eval is None:
        t_eval = np.linspace(t0, tn, 1000)
    y = np.array(y0)
    t_results = []
    y_results = []
    for i in range(len(t_eval)-1):
        h = t_eval[i+1] - t_eval[i]
        if method == 'RK4':
            y = RK4(t_eval[i], y, func, h, args)
        elif method == 'Euler':
            y = Euler(t_eval[i], y, func, h, args)
        t_results.append(t_eval[i+1])
        y_results.append(y)
    return OdeResult(np.array(t_results).transpose(), np.array(y_results).transpose())


class Newton(PhysicsModel):
    def __init__(self, G: float, dim=3):
        self.G: float = G
        self.dim = dim

    @staticmethod
    def dv_dt(r: np.ndarray, m: np.ndarray, G: float):
        h = r[:, np.newaxis, :] - r[:, :, np.newaxis]
        h_norm_cubic = np.linalg.norm(h, axis=0) ** 3
        h_mul = h * m[np.newaxis, np.newaxis, :]
        np.fill_diagonal(h_norm_cubic, np.inf)
        return G * np.sum(h_mul / h_norm_cubic, axis=2)

    @staticmethod
    def dr_dt(v: np.ndarray):
        return np.array(v)

    @staticmethod
    def dy_dt(t, y, m, G, dim):
        n = len(m)
        r = y[:dim * n].reshape((dim, n))
        v = y[dim * n:].reshape((dim, n))
        dr = Newton.dr_dt(v)
        dv = Newton.dv_dt(r, m, G)
        return np.concatenate([dr.flatten(), dv.flatten()])

    def simulate(self, s0: WorldState, t: float, samples: int) -> list[WorldState]:
        r0 = np.array([body.transform.position for body in s0.bodies]).transpose()
        v0 = np.array([body.rigid_body.velocity for body in s0.bodies]).transpose()
        m = np.array([body.rigid_body.mass for body in s0.bodies])
        y0 = np.concatenate([r0.flatten(), v0.flatten()])
        t_span = (0, t)
        t_eval = np.linspace(t_span[0], t_span[1], samples)
        # result = solve_ivp(Newton.dy_dt, t_span, y0, method='DOP853', args=(m, self.G, self.dim), t_eval=t_eval)
        # result = solve_ivp(Newton.dy_dt, t_span, y0, method='RK45', args=(m, self.G, self.dim), t_eval=t_eval)
        result = manual_solve_ivp(Newton.dy_dt, t_span, y0, 'RK4', args=(m, self.G, self.dim), t_eval=t_eval)
        # result = manual_solve_ivp(Newton.dy_dt, t_span, y0, 'Euler', args=(m, self.G, self.dim), t_eval=t_eval)
        states = []
        n = len(s0.bodies)
        for ti, y in zip(result.t, np.transpose(result.y)):
            new_bodies = []
            ri = y[:n * self.dim].reshape((self.dim, n))
            vi = y[n * self.dim:].reshape((self.dim, n))
            for i, body in enumerate(s0.bodies):
                new_body = Body(
                    RigidBodyComponent(body.rigid_body.mass, vi[:, i]),
                    TransformComponent(ri[:, i])
                )
                new_bodies.append(new_body)
            state = WorldState(ti, new_bodies)
            states.append(state)

        return states


class World:
    def __init__(self, physics_model: PhysicsModel):
        self.physics_model = physics_model
