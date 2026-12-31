"""Let thousands of trained robots walk straight lines and note what every half metre cost them.

    python -m sure_footed.collect models/walk.pt results/cost.npz --minutes 4
"""

import argparse
import time

import numpy as np
import torch

from .cost import STRETCH, look
from .courses import LENGTH, WIDTH, course
from .env import WalkEnv
from .follow import AHEAD
from .model import STANDING_HEIGHT
from .policy import network
from .terrain import CELL, Terrain

ACROSS, DOWN = 4, 6  # courses side by side on one big ground
TOO_LONG = 5.0  # s for half a metre: stuck


def many_courses(first_seed):
    """Twenty-four courses put together; also the middles of their seams are walked over."""
    grounds = [course(first_seed + i).ground for i in range(ACROSS * DOWN)]
    rows = round(WIDTH / CELL), round(LENGTH / CELL)

    def join(name):
        return np.block([[getattr(grounds[r * ACROSS + c], name)[:rows[0], :rows[1]]
                          for c in range(ACROSS)] for r in range(DOWN)])
    return Terrain(join('heights'), join('friction'))


class Collector:
    def __init__(self, policy, ground, robots, seed):
        self.env = WalkEnv(robots, True, seed, ground=ground)
        self.policy = network(policy, self.env.device)
        self.ground, self.robots = ground, robots
        n, device = robots, self.env.device
        self.origin = torch.zeros(n, 2, device=device)
        self.way = torch.zeros(n, 2, device=device)
        self.speed = torch.zeros(n, device=device)
        self.count = torch.zeros(n, dtype=torch.long, device=device)  # stretches done
        self.clock = torch.zeros(n, device=device)
        self.energy = torch.zeros(n, device=device)
        self.rows = []
        self._begin(torch.ones(n, dtype=torch.bool, device=device))

    def _begin(self, who):
        """Put robots to random places and send them in random directions."""
        env, n = self.env, self.robots
        env._reset(who)
        place = (env.half - 1.5) * env._uniform(n, 2)
        angle = np.pi * env._uniform(n)
        way = torch.stack((angle.cos(), angle.sin()), dim=1)
        speed = 0.3 + 0.9 * torch.rand(n, device=env.device)
        pick = who[:, None]
        self.origin = torch.where(pick, place, self.origin)
        self.way = torch.where(pick, way, self.way)
        self.speed = torch.where(who, speed, self.speed)
        self.count, self.clock, self.energy = (
            v * ~who for v in (self.count, self.clock, self.energy))
        # Above the highest ground under the body, so that no foot starts inside it.
        spots = place[:, None] + env.scan_points[None] * 0.6
        env.qpos[:, :2] = torch.where(pick, place, env.qpos[:, :2])
        env.qpos[:, 2] = torch.where(who, env._height(spots).amax(dim=1) + STANDING_HEIGHT + 0.02,
                                     env.qpos[:, 2])
        env.qpos[:, 3] = torch.where(who, (angle / 2).cos(), env.qpos[:, 3])
        env.qpos[:, 6] = torch.where(who, (angle / 2).sin(), env.qpos[:, 6])
        env.qvel[:] = torch.where(pick, 0, env.qvel)

    def _note(self, who, failed):
        begin = self.origin + self.way * (self.count * STRETCH)[:, None]
        self.rows.append(torch.cat((begin, self.way, self.speed[:, None], self.clock[:, None],
                                    self.energy[:, None], failed[:, None].float()),
                                   dim=1)[who].cpu())

    def step(self):
        env = self.env
        offset = env.qpos[:, :2] - self.origin
        along = (offset * self.way).sum(dim=1)
        aim = self.origin + self.way * (along + AHEAD)[:, None] - env.qpos[:, :2]
        w, x, y, z = env.qpos[:, 3:7].unbind(dim=1)
        heading = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        turn = torch.atan2(aim[:, 1], aim[:, 0]) - heading
        turn = torch.atan2(turn.sin(), turn.cos())
        env.command = torch.stack((self.speed * turn.cos().clamp(min=0) ** 2,
                                   torch.zeros_like(turn), (2 * turn).clamp(-1, 1)), dim=1)
        _, work, fallen, _ = env.step(self.policy(env.get_observations()['policy']))
        self.clock += env.dt
        self.energy += work

        offset = env.qpos[:, :2] - self.origin
        along = (offset * self.way).sum(dim=1)
        aside = (offset - along[:, None] * self.way).norm(dim=1) > 0.6
        failed = fallen | (self.clock > TOO_LONG) | aside
        passed = ~failed & (along >= (self.count + 1) * STRETCH)
        # The first stretch is getting under way, and a fall in it may be a bad start.
        noted = (passed | failed) & (self.count > 0)
        if noted.any():
            self._note(noted, failed)
        self.count += passed
        self.clock, self.energy = self.clock * ~passed, self.energy * ~passed
        outside = (env.qpos[:, :2].abs() > env.half - 1.2).any(dim=1)
        again = failed | outside | (self.count > 14)
        if again.any():
            self._begin(again)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('policy')
    parser.add_argument('output')
    parser.add_argument('--minutes', type=float, default=4)
    parser.add_argument('--robots', type=int, default=4096)
    parser.add_argument('--first-seed', type=int, default=0)
    options = parser.parse_args()
    ground = many_courses(options.first_seed)
    with torch.inference_mode():
        collector = Collector(options.policy, ground, options.robots, options.first_seed)
        end = time.time() + 60 * options.minutes
        while time.time() < end:
            collector.step()
    rows = torch.cat(collector.rows).numpy()
    heading = np.arctan2(rows[:, 3], rows[:, 2])
    heights, friction = look(ground, rows[:, 0], rows[:, 1], heading)
    np.savez_compressed(options.output, heights=heights.astype(np.float16),
                        friction=friction.astype(np.float16), speed=rows[:, 4], time=rows[:, 5],
                        energy=rows[:, 6], failed=rows[:, 7] > 0)
    print(len(rows), 'stretches,', f'{rows[:, 7].mean():.1%} failed')


if __name__ == '__main__':
    main()
