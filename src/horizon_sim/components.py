import numpy as np


class RigidBodyComponent:
    def __init__(self, mass: float, velocity: np.ndarray):
        self.mass: float = mass
        self.velocity: np.ndarray = np.copy(velocity)


class TransformComponent:
    def __init__(self, position: np.ndarray):
        self.position: np.ndarray = position
