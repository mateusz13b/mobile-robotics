"""What half a metre of ground costs the robot: time, energy and the risk of not getting over it.

A small network learns it from the robot's own walks. It sees the heights and the friction ahead,
turned into the direction of the walk, and the speed.
"""

import numpy as np
import torch
from torch import nn

STRETCH = 0.5  # m, the piece of the way one prediction is about
# Where the network looks, in the direction of the walk: from the hind feet to past the stretch.
LOOK = np.array([(x / 10, y / 10) for x in range(-3, 9) for y in range(-3, 4)])


def look(ground, x, y, heading):
    """Heights relative to the start of the stretch, and friction, at the points of LOOK."""
    c, s = np.cos(heading)[..., None], np.sin(heading)[..., None]
    px = x[..., None] + c * LOOK[:, 0] - s * LOOK[:, 1]
    py = y[..., None] + s * LOOK[:, 0] + c * LOOK[:, 1]
    heights = ground.height(px, py) - ground.height(x, y)[..., None]
    return heights.astype(np.float32), ground.grip(px, py).astype(np.float32)


def features(heights, friction, speed):
    return np.concatenate((5 * heights.clip(-0.6, 0.6), 2 * friction, speed[..., None]),
                          axis=-1).astype(np.float32)


class CostNetwork(nn.Module):
    """Gives the logarithms of time and energy, and the logit of failing."""

    def __init__(self):
        super().__init__()
        self.layers = nn.Sequential(nn.Linear(2 * len(LOOK) + 1, 256), nn.ELU(),
                                    nn.Linear(256, 128), nn.ELU(), nn.Linear(128, 3))

    def forward(self, seen):
        return self.layers(seen)

    @torch.inference_mode()
    def predict(self, seen):
        """Time in s, energy in J and the chance of failing, for rows of features."""
        out = torch.cat([self(part) for part in torch.as_tensor(seen).split(65536)])
        return (out[:, 0].exp().numpy(), out[:, 1].exp().numpy(),
                out[:, 2].sigmoid().numpy())


def load(path):
    network = CostNetwork()
    network.load_state_dict(torch.load(path, map_location='cpu', weights_only=True))
    return network.eval()


def hand_features(heights):
    """What a person would look at: the highest step and the slope ahead."""
    grid = heights.reshape(*heights.shape[:-1], 12, 7)
    step = abs(np.diff(grid, axis=-2)).max(axis=(-2, -1))
    slope = abs(grid[..., 8, :].mean(axis=-1) - grid[..., 3, :].mean(axis=-1)) / STRETCH
    return step, slope
