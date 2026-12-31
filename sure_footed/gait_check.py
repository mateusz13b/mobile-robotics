"""Does the policy walk well enough to go on?

    python -m sure_footed.gait_check logs/flat/policy.pt            # goal 1, level floor
    python -m sure_footed.gait_check logs/rough/policy.pt --rough   # goal 2, medium ground
"""

import argparse
import json
from collections import Counter
from multiprocessing import get_context

import numpy as np

from .follow import Follower, heading_of
from .terrain import KINDS, Terrain, flat, patch
from .walk import has_fallen, walk

WALKS = 100


def _policy(path, terrain):
    import torch
    torch.set_num_threads(1)
    from .policy import Policy
    return Policy(path, terrain, (0, 0, 0))


def level_walk(job):
    """Ten seconds with one random command on a level floor."""
    path, seed = job
    rng = np.random.default_rng(seed)
    command = rng.uniform((-0.5, -0.4, -1.0), (1.2, 0.4, 1.0))
    ground = flat(30)
    policy = _policy(path, ground)
    policy.command = command
    speeds, fell = [], []

    def look(model, data):
        heading = heading_of(data)
        c, s = np.cos(heading), np.sin(heading)
        vx, vy = data.qvel[:2]
        speeds.append((c * vx + s * vy, -s * vx + c * vy))
        fell.append(has_fallen(data, ground))
        return fell[-1]

    record = walk(policy, 10, ground, on_decision=look)
    # A step makes the body swing, so the mean over a second counts, after two to get going.
    steady = np.array(speeds[100:])
    error = np.nan
    if len(steady) >= 50:
        means = steady[:len(steady) // 50 * 50].reshape(-1, 50, 2).mean(axis=1)
        error = float(np.linalg.norm(means - command[:2], axis=1).mean())
    return {'ok': not fell[-1], 'error': error, **record.summary()}


def rough_walk(job):
    """Three metres straight out over one ground of medium difficulty."""
    path, seed = job
    rng = np.random.default_rng(seed)
    kind = KINDS[seed % len(KINDS)]
    heights = patch(kind, rng.uniform(0.4, 0.6), rng, 161)
    ground = Terrain(heights, np.full_like(heights, rng.uniform(0.5, 1.0)))
    heading = rng.uniform(-np.pi, np.pi)
    policy = _policy(path, ground)
    follower = Follower([(0, 0), 3.6 * np.array([np.cos(heading), np.sin(heading)])], 0.6)
    state = {'ok': False}

    def look(model, data):
        policy.command = follower.command(data.qpos[:2], heading_of(data))
        state['ok'] = bool(np.linalg.norm(data.qpos[:2]) > 3)
        return state['ok'] or has_fallen(data, ground)

    record = walk(policy, 15, ground, start=(0, 0, heading), on_decision=look)
    return {'ok': state['ok'], 'kind': kind, **record.summary()}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('policy')
    parser.add_argument('--rough', action='store_true')
    parser.add_argument('--first-seed', type=int, default=0)
    parser.add_argument('--jobs', type=int, default=10)
    options = parser.parse_args()
    seeds = range(options.first_seed, options.first_seed + WALKS)
    with get_context('spawn').Pool(options.jobs) as pool:
        walks = pool.map(rough_walk if options.rough else level_walk,
                         [(options.policy, seed) for seed in seeds], chunksize=5)
    result = {
        'passed': sum(w['ok'] for w in walks),
        'cost_of_transport': float(np.median([w['cost_of_transport'] or np.nan for w in walks])),
        'greatest_load': max(w['greatest_load'] for w in walks),
        'share_above_90_load': float(np.mean([w['share_above_90_load'] for w in walks])),
        'greatest_speed': max(w['greatest_speed'] for w in walks),
        'share_above_speed_limit': float(np.mean([w['share_above_speed_limit'] for w in walks])),
    }
    if options.rough:
        result['failed'] = dict(Counter(w['kind'] for w in walks if not w['ok']))
    else:
        result['speed_error'] = float(np.nanmean([w['error'] for w in walks]))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
