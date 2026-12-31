"""The trained policy as a controller for one robot on the CPU."""

import torch
from torch import nn

from .env import ACTION_SCALE, SCAN, observe, to_body
from .model import STANDING, STANDING_HEIGHT

LAYERS = (512, 256, 128)


def network(path, device='cpu'):
    """The walking network with its saved weights."""
    weights = torch.load(path, map_location=device, weights_only=True)
    sizes, layers = (2 * 3 + 6 + 36 + len(SCAN), *LAYERS), []
    for before, after in zip(sizes, sizes[1:]):
        layers += [nn.Linear(before, after), nn.ELU()]
    built = nn.Sequential(*layers, nn.Linear(LAYERS[-1], 12)).to(device)
    built.load_state_dict(weights)
    return built.eval()


def save_network(checkpoint, path):
    """Keep only the weights of the actor from a checkpoint of rsl_rl."""
    actor = torch.load(checkpoint, map_location='cpu', weights_only=False)['actor_state_dict']
    torch.save({name.removeprefix('mlp.'): value for name, value in actor.items()
                if name.startswith('mlp.')}, path)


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
        self.network = network(path)
        self.terrain, self.command = terrain, command
        self.action = torch.zeros(1, 12)

    @torch.inference_mode()
    def __call__(self, data):
        seen = observation(data, self.terrain, self.command, self.action)
        self.action = self.network(seen).clamp(-10, 10)
        return STANDING + ACTION_SCALE * self.action[0].double().numpy()
