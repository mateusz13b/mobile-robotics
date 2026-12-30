"""The trained policy as a controller for one robot on the CPU."""

import torch

from .env import ACTION_SCALE, SCAN, observe, to_body
from .model import STANDING, STANDING_HEIGHT


def observation(data, terrain, command, action):
    """What the policy sees, without noise, from the state of the simulator."""
    state = torch.as_tensor(data.qpos, dtype=torch.float32)[None]
    motion = torch.as_tensor(data.qvel, dtype=torch.float32)[None]
    quaternion = state[:, 3:7]
    w, x, y, z = quaternion.unbind(dim=1)
    heading = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    px, py = torch.tensor(SCAN).T
    ground = terrain.height((state[:, 0] + heading.cos() * px - heading.sin() * py).numpy(),
                            (state[:, 1] + heading.sin() * px + heading.cos() * py).numpy())
    return observe(
        speed=to_body(quaternion, motion[:, :3]), turning=motion[:, 3:6],
        gravity=to_body(quaternion, torch.tensor([[0.0, 0.0, -1.0]])),
        command=torch.as_tensor(command, dtype=torch.float32)[None],
        position=state[:, 7:] - torch.as_tensor(STANDING, dtype=torch.float32),
        velocity=motion[:, 6:], action=action,
        scan=torch.as_tensor(ground, dtype=torch.float32)[None]
        - (state[:, 2:3] - STANDING_HEIGHT))


class Policy:
    """Turns a wanted speed (forward, sideways, turning) into wanted angles of the joints."""

    def __init__(self, path, terrain, command=(0.6, 0, 0)):
        self.network = torch.jit.load(path, map_location='cpu').eval()
        self.terrain, self.command = terrain, command
        self.action = torch.zeros(1, 12)

    @torch.inference_mode()
    def __call__(self, data):
        seen = observation(data, self.terrain, self.command, self.action)
        self.action = self.network(seen).clamp(-10, 10)
        return STANDING + ACTION_SCALE * self.action[0].double().numpy()
