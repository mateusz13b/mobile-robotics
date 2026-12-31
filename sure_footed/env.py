"""Thousands of robots learning at once on the GPU (MuJoCo Warp), in the form rsl_rl expects."""

import math

import mujoco_warp as mjw
import torch
import warp as wp
from rsl_rl.env import VecEnv
from tensordict import TensorDict

from . import motor
from .model import LEGS, STANDING, STANDING_HEIGHT, TIME_STEP, build, limits
from .terrain import TILE, flat, training_grounds
from .walk import STEPS_PER_DECISION

ACTION_SCALE = 0.25  # rad for an action of one
SLOWEST = (-0.5, -0.4, -1.0)  # forward and sideways m/s, turning rad/s
FASTEST = (1.2, 0.4, 1.0)

# The heights the robot knows around itself: 1.6 m along and 1 m across, every 10 cm.
SCAN = [(x / 10, y / 10) for x in range(-8, 9) for y in range(-5, 6)]

# Reward per second, for a fall per event. Tracking the command pays, the rest costs.
REWARDS = {
    'follow_speed': 1.5,
    'follow_turn': 0.75,
    'bounce': -1.0,  # vertical speed of the body
    'wobble': -0.05,  # rolling and pitching speed
    'tilt': -1.0,
    'torque': -2e-4,
    'power': -2e-4,
    'acceleration': -2.5e-7,
    'jerky': -0.01,  # change of the action
    'overload': -0.5,  # torque above 90 % of the limit
    'overspeed': -0.5,  # speed above 90 % of the limit
    'joint_end': -5.0,
    'slip': -0.1,
    'pose': -0.05,
    'step_time': 1.0,  # long steps instead of trembling
    'fall': -1.0,
}

# Real sensors are not exact: half the width of the noise.
NOISE = {'speed': 0.1, 'turning': 0.2, 'gravity': 0.05, 'position': 0.01, 'velocity': 1.5,
         'scan': 0.02}


def to_body(quaternion, vector):
    """Turn a vector of the world into the frame of the body."""
    w, axis = quaternion[:, :1], -quaternion[:, 1:]
    twice = 2 * torch.cross(axis, vector, dim=-1)
    return vector + w * twice + torch.cross(axis, twice, dim=-1)


def observe(speed, turning, gravity, command, position, velocity, action, scan):
    """What the policy sees, scaled to about one. The exam on the CPU builds the same."""
    return torch.cat((2 * speed, 0.25 * turning, gravity, command, position, 0.05 * velocity,
                      action, 5 * scan.clamp(-0.5, 0.5)), dim=-1)


class WalkEnv(VecEnv):
    """Robots that learn to follow a wanted speed."""

    def __init__(self, robots, rough, seed=0, device='cuda:0', ground=None):
        self.num_envs, self.num_actions, self.device = robots, 12, device
        self.max_episode_length = 1000  # decisions, 20 s
        self.cfg = {'robots': robots, 'rough': rough, 'seed': seed, 'rewards': REWARDS}
        self.rough = rough
        self.dt = TIME_STEP * STEPS_PER_DECISION
        torch.manual_seed(seed)

        # Only walking, on a given ground: no rewards, noise, pushes or new starts.
        self.learning = ground is None
        if ground is not None:
            self.ground, middles = ground, [[[0, 0]]]
        elif rough:
            self.ground, middles = training_grounds(seed)
        else:
            self.ground, middles = flat(30), [[[0, 0]]]
        self.middles = self._tensor(middles)
        self.heights = self._tensor(self.ground.heights)
        self.friction = self._tensor(self.ground.friction)
        self.half = self._tensor(self.ground.half)

        self.mj_model = build(self.ground)
        self.model = mjw.put_model(self.mj_model, batch_sizes={'geom_friction': robots})
        # Five iterations are enough on the GPU (the test compares it with the CPU, which needs
        # its usual number). Lost contacts would still be reported.
        self.model.opt.iterations, self.model.opt.ls_iterations = 5, 10
        self.model.opt.warn_overflow &= ~int(
            mjw.OverflowType.ITERATIONS | mjw.OverflowType.LS_ITERATIONS)
        # Per robot: at most 60 touching points and 200 rows of the contact solver.
        self.data = mjw.make_data(self.mj_model, nworld=robots, nconmax=60, njmax=200)
        self.qpos, self.qvel = wp.to_torch(self.data.qpos), wp.to_torch(self.data.qvel)
        self.ctrl = wp.to_torch(self.data.ctrl)
        self.touch = wp.to_torch(self.data.sensordata)
        self.sites = wp.to_torch(self.data.site_xpos)
        self.geom_friction = wp.to_torch(self.model.geom_friction)
        self.feet_sites = [self.mj_model.site(f'{leg}_foot').id for leg in LEGS]
        self.feet_geoms = [self.mj_model.geom(f'{leg}_foot').id for leg in LEGS]
        with wp.ScopedCapture(device=device) as capture:
            mjw.step(self.model, self.data)
        self.step_graph = capture.graph

        limit = {name: self._tensor(value) for name, value in limits().items()}
        self.effort, self.speed = limit['effort'], limit['velocity']
        middle, reach = (limit['lower'] + limit['upper']) / 2, limit['upper'] - limit['lower']
        self.soft_lower, self.soft_upper = middle - 0.45 * reach, middle + 0.45 * reach
        self.standing = self._tensor(STANDING)
        self.slowest, self.fastest = self._tensor(SLOWEST), self._tensor(FASTEST)
        self.scan_points = self._tensor(SCAN)

        self.episode_length_buf = torch.zeros(robots, dtype=torch.long, device=device)
        self.level = torch.randint(0, min(2, len(middles)), (robots,), device=device)
        self.kind = torch.arange(robots, device=device) % self.middles.shape[1]
        self.start = torch.zeros(robots, 2, device=device)
        self.command = torch.zeros(robots, 3, device=device)
        # On rough ground most robots cross their tile straight on, as they will on a course.
        self.straight = torch.arange(robots, device=device) % 10 < 7 * rough
        self.direction = torch.zeros(robots, device=device)
        self.grip = torch.ones(robots, 1, device=device)
        self.action = torch.zeros(robots, 12, device=device)
        self.air_time = torch.zeros(robots, 4, device=device)
        self.feet = torch.zeros(robots, 4, 3, device=device)
        self.sums = {name: torch.zeros(robots, device=device) for name in REWARDS}
        self._reset(torch.ones(robots, dtype=torch.bool, device=device))

    def _tensor(self, values):
        return torch.as_tensor(values, dtype=torch.float32, device=self.device)

    def _uniform(self, *shape):
        return 2 * torch.rand(*shape, device=self.device) - 1

    def _height(self, points):
        """The height of the ground at points (..., 2), as Terrain.height gives it."""
        rows, columns = self.heights.shape
        place = (points + self.half) / self.ground.cell
        column = place[..., 0].clamp(0, columns - 1.001)
        row = place[..., 1].clamp(0, rows - 1.001)
        c, r = column.long(), row.long()
        u, v = column - c, row - r
        z = self.heights
        return ((z[r, c] * (1 - u) + z[r, c + 1] * u) * (1 - v)
                + (z[r + 1, c] * (1 - u) + z[r + 1, c + 1] * u) * v)

    def _friction_at(self, points):
        rows, columns = self.friction.shape
        place = ((points + self.half) / self.ground.cell).round().long()
        return self.friction[place[..., 1].clamp(0, rows - 1), place[..., 0].clamp(0, columns - 1)]

    def _heading(self):
        w, x, y, z = self.qpos[:, 3:7].unbind(dim=1)
        return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def _keep_direction(self):
        """The turning speed that brings the robots that go straight back to their direction."""
        turn = self.direction - self._heading()
        turn = (2 * torch.atan2(turn.sin(), turn.cos())).clamp(-1, 1)
        self.command[:, 2] = torch.where(self.straight, turn, self.command[:, 2])

    def _new_commands(self, who):
        share = torch.rand(self.num_envs, 3, device=self.device)
        command = self.slowest + share * (self.fastest - self.slowest)
        # One robot in ten learns to stand still.
        command *= torch.rand(self.num_envs, 1, device=self.device) > 0.1
        ahead = torch.zeros_like(command)
        ahead[:, 0] = 0.3 + 0.9 * share[:, 0]
        command = torch.where(self.straight[:, None], ahead, command)
        self.command = torch.where(who[:, None], command, self.command)

    def _reset(self, who):
        """Put the robots `who` back to a start, on a harder ground if they did well."""
        if self.rough:
            gone = (self.qpos[:, :2] - self.start).norm(dim=1)
            wanted = self.command[:, :2].norm(dim=1) * self.episode_length_buf * self.dt
            up = who & (gone > TILE / 2)
            down = who & ~up & self.straight & (gone < 0.5 * wanted)
            self.level += up.long() - down.long()
            hardest = self.middles.shape[0]
            # Whoever has mastered the hardest ground goes to a random one.
            anywhere = torch.randint(0, hardest, (self.num_envs,), device=self.device)
            self.level = torch.where(self.level >= hardest, anywhere, self.level).clamp(min=0)

        middle = self.middles[self.level, self.kind]
        self.start = torch.where(who[:, None], middle + 0.3 * self._uniform(self.num_envs, 2),
                                 self.start)
        heading = math.pi * self._uniform(self.num_envs) / 2
        self.direction = torch.where(who, 2 * heading, self.direction)
        qpos = torch.zeros_like(self.qpos)
        qpos[:, :2] = self.start
        qpos[:, 2] = self._height(self.start) + STANDING_HEIGHT + 0.03
        qpos[:, 3], qpos[:, 6] = heading.cos(), heading.sin()
        qpos[:, 7:] = self.standing + 0.1 * self._uniform(self.num_envs, 12)
        mjw.reset_data(self.model, self.data, reset=wp.from_torch(who))
        self.qpos[:] = torch.where(who[:, None], qpos, self.qpos)
        self.qvel[:] = torch.where(who[:, None], 0.3 * self._uniform(*self.qvel.shape), self.qvel)

        grip = 1 + 0.25 * self._uniform(self.num_envs, 1)
        self.grip = torch.where(who[:, None], grip, self.grip)
        self.action = self.action * ~who[:, None]
        self.air_time = self.air_time * ~who[:, None]
        self.episode_length_buf = self.episode_length_buf * ~who
        self._new_commands(who)

    def get_observations(self):
        quaternion = self.qpos[:, 3:7]
        speed = to_body(quaternion, self.qvel[:, :3])
        turning = self.qvel[:, 3:6]
        gravity = to_body(quaternion, self._tensor([[0, 0, -1]]).expand(self.num_envs, 3))
        position, velocity = self.qpos[:, 7:] - self.standing, self.qvel[:, 6:]
        heading = self._heading()[:, None]
        px, py = self.scan_points.T
        around = torch.stack((heading.cos() * px - heading.sin() * py,
                              heading.sin() * px + heading.cos() * py), dim=-1)
        scan = (self._height(self.qpos[:, None, :2] + around)
                - (self.qpos[:, 2:3] - STANDING_HEIGHT))
        exact = {'speed': speed, 'turning': turning, 'gravity': gravity, 'position': position,
                 'velocity': velocity, 'scan': scan}
        noisy = {name: value + self.learning * NOISE[name] * self._uniform(*value.shape)
                 for name, value in exact.items()}
        return TensorDict(
            {'policy': observe(command=self.command, action=self.action, **noisy),
             'critic': torch.cat((observe(command=self.command, action=self.action, **exact),
                                  self.touch > 1, self.grip), dim=1)},
            batch_size=[self.num_envs], device=self.device)

    def step(self, actions):
        actions = actions.clamp(-10, 10)
        target = self.standing + ACTION_SCALE * actions
        self.geom_friction[:, self.feet_geoms, 0] = (
            self._friction_at(self.feet[..., :2]) * self.grip)
        velocity_before = self.qvel[:, 6:].clone()
        load = torch.zeros_like(self.ctrl)
        work = torch.zeros(self.num_envs, device=self.device)
        for _ in range(STEPS_PER_DECISION):
            self.ctrl[:] = motor.torque(target, self.qpos[:, 7:], self.qvel[:, 6:],
                                        self.effort, self.speed)
            wp.capture_launch(self.step_graph)
            load += self.ctrl.square() / STEPS_PER_DECISION
            work += (self.ctrl * self.qvel[:, 6:]).clamp(min=0).sum(dim=1) / STEPS_PER_DECISION
        self.episode_length_buf = self.episode_length_buf + 1

        feet = self.sites[:, self.feet_sites].clone()
        feet_speed = (feet - self.feet)[..., :2].norm(dim=-1) / self.dt
        feet_speed = feet_speed * (self.episode_length_buf > 1)[:, None]
        self.feet = feet
        touching = self.touch > 1
        landed = touching & (self.air_time > 0)
        self.air_time = self.air_time + self.dt

        # A robot that exploded in the simulator counts as fallen and starts again.
        broken = ~(self.qpos.isfinite().all(dim=1) & self.qvel.isfinite().all(dim=1))
        self.qpos[:] = torch.where(broken[:, None], self.qpos.nan_to_num(0, 0, 0), self.qpos)
        self.qvel[:] = torch.where(broken[:, None], 0, self.qvel)
        quaternion, velocity = self.qpos[:, 3:7], self.qvel[:, 6:]
        speed = to_body(quaternion, self.qvel[:, :3])
        gravity = to_body(quaternion, self._tensor([[0, 0, -1]]).expand(self.num_envs, 3))
        clearance = self.qpos[:, 2] - self._height(self.qpos[:, :2])
        fallen = broken | (gravity[:, 2] > -0.5) | (clearance < 0.12)
        if not self.learning:
            self.action = actions
            return self.get_observations(), work * self.dt, fallen, {}

        moving = self.command.norm(dim=1) > 0.1
        away = self.qpos[:, 7:] - self.standing
        beyond = ((self.soft_lower - self.qpos[:, 7:]).clamp(min=0)
                  + (self.qpos[:, 7:] - self.soft_upper).clamp(min=0))
        amounts = {
            'follow_speed': torch.exp(
                -(self.command[:, :2] - speed[:, :2]).square().sum(dim=1) / 0.25),
            'follow_turn': torch.exp(-(self.command[:, 2] - self.qvel[:, 5]).square() / 0.25),
            'bounce': self.qvel[:, 2].square(),
            'wobble': self.qvel[:, 3:5].square().sum(dim=1),
            'tilt': gravity[:, :2].square().sum(dim=1),
            'torque': load.sum(dim=1),
            'power': work,
            'acceleration': ((velocity - velocity_before) / self.dt).square().sum(dim=1),
            'jerky': (actions - self.action).square().sum(dim=1),
            'overload': (load.sqrt() / self.effort - 0.9).clamp(min=0).sum(dim=1),
            'overspeed': (velocity.abs() / self.speed - 0.9).clamp(0, 1).sum(dim=1),
            'joint_end': beyond.sum(dim=1),
            'slip': (feet_speed.square() * touching).sum(dim=1),
            # Standing still means the standing pose; a walking robot is freer.
            'pose': away.square().sum(dim=1) * torch.where(moving, 1.0, 20.0),
            'step_time': ((self.air_time - 0.3) * landed).sum(dim=1) * moving,
            'fall': fallen / self.dt,
        }
        self.air_time = self.air_time * ~touching
        reward = torch.zeros(self.num_envs, device=self.device)
        for name, amount in amounts.items():
            part = REWARDS[name] * self.dt * amount.nan_to_num(0, 0, 0)
            reward += part
            self.sums[name] += part
        self.action = actions

        outside = (self.qpos[:, :2].abs() > self.half - 1).any(dim=1)
        crossed = self.straight & ((self.qpos[:, :2] - self.start).norm(dim=1) > TILE / 2 + 0.2)
        late = (self.episode_length_buf >= self.max_episode_length) | outside | crossed
        done = fallen | late
        extras = {'time_outs': late & ~fallen}
        if done.any():
            extras['log'] = {f'/reward/{name}': total[done].mean() / 20
                             for name, total in self.sums.items()}
            extras['log']['/fallen'] = fallen[done].float().mean()
            extras['log']['/level'] = self.level.float().mean()
            for total in self.sums.values():
                total *= ~done
            self._reset(done)

        # Every 5 s, at a moment of its own, a robot gets a new command and now and then a push.
        clock = self.episode_length_buf + 37 * torch.arange(self.num_envs, device=self.device)
        self._new_commands((clock % 250 == 0) & ~self.straight)
        self._keep_direction()
        pushed = clock % 400 == 0
        self.qvel[:, :2] += 0.7 * self._uniform(self.num_envs, 2) * pushed[:, None]
        return self.get_observations(), reward, done.long(), extras
