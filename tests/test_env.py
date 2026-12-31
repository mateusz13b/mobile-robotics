"""The training sees the same robot and the same ground as the exam on the CPU."""

import mujoco
import numpy as np
import pytest

torch = pytest.importorskip('torch')
pytest.importorskip('mujoco_warp')

from sure_footed import motor  # noqa: E402
from sure_footed.env import WalkEnv, to_body  # noqa: E402
from sure_footed.model import STANDING  # noqa: E402
from sure_footed.policy import observation  # noqa: E402
from sure_footed.walk import STEPS_PER_DECISION  # noqa: E402

DEVICE = 'cuda:0' if torch.cuda.is_available() else 'cpu'


@pytest.fixture(scope='module')
def env():
    return WalkEnv(4, rough=True, seed=2, device=DEVICE)


def test_turning_into_the_body():
    rng = np.random.default_rng(0)
    quaternion, vector = rng.normal(size=4), rng.normal(size=3)
    quaternion /= np.linalg.norm(quaternion)
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, quaternion)
    mine = to_body(torch.tensor(quaternion)[None], torch.tensor(vector)[None])[0]
    np.testing.assert_allclose(mine, rotation.reshape(3, 3).T @ vector, atol=1e-12)


def test_height_is_the_same_on_both_sides(env):
    points = np.random.default_rng(0).uniform(-15, 15, (500, 2))
    mine = env._height(env._tensor(points)).cpu().numpy()
    np.testing.assert_allclose(mine, env.ground.height(*points.T), atol=2e-3)


def test_policy_sees_the_same_on_both_sides(env):
    env.step(0.5 * torch.ones(4, 12, device=DEVICE))
    seen = env.get_observations()['critic'][:, :-5].cpu()
    for robot in range(4):
        data = mujoco.MjData(env.mj_model)
        data.qpos[:], data.qvel[:] = env.qpos[robot].cpu(), env.qvel[robot].cpu()
        mine = observation(data, env.ground, env.command[robot].cpu(),
                           env.action[robot:robot + 1].cpu())
        np.testing.assert_allclose(mine[0], seen[robot], atol=2e-2)


def test_both_simulators_move_alike(env):
    env._reset(torch.ones(4, dtype=torch.bool, device=DEVICE))
    data = mujoco.MjData(env.mj_model)
    data.qpos[:], data.qvel[:] = env.qpos[0].cpu(), env.qvel[0].cpu()
    env.episode_length_buf[:] = 1  # neither a push nor a new command within the test
    # The friction under the feet is random in training; give both the same.
    env.friction, env.grip = torch.full_like(env.friction, 0.8), torch.ones_like(env.grip)
    env.mj_model.geom_friction[env.feet_geoms, 0] = 0.8
    limit = env.effort.cpu().numpy(), env.speed.cpu().numpy()
    for _ in range(25):
        env.step(torch.zeros(4, 12, device=DEVICE))
        for _ in range(STEPS_PER_DECISION):
            data.ctrl[:] = motor.torque(STANDING, data.qpos[7:], data.qvel[6:], *limit)
            mujoco.mj_step(env.mj_model, data)
    np.testing.assert_allclose(env.qpos[0].cpu(), data.qpos, atol=0.03)


def test_fallen_robots_start_again(env):
    env.qpos[1, 3:7] = env._tensor([0, 1, 0, 0])  # on its back
    _, reward, done, extras = env.step(torch.zeros(4, 12, device=DEVICE))
    assert done[1] == 1 and not extras['time_outs'][1]
    assert reward[1] < -0.5
    assert env.episode_length_buf[1] == 0
    assert env.qpos[1, 3].abs() > 0.5


def test_ppo_accepts_the_environment(env):
    from rsl_rl.runners import OnPolicyRunner

    from sure_footed.train import settings
    runner = OnPolicyRunner(env, settings(), device=DEVICE)
    action = runner.get_inference_policy(DEVICE)(env.get_observations())
    assert action.shape == (4, 12)
