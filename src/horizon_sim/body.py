from horizon_sim.components import RigidBodyComponent, TransformComponent


class Body:
    def __init__(self, rigid_body: RigidBodyComponent, transform: TransformComponent):
        self.rigid_body = rigid_body
        self.transform = transform
