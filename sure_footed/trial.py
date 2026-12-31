"""Send the robot over courses with each of the planners and compare them.

    python -m sure_footed.trial results/check --first 4000 --count 50
"""

import argparse
import json
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .courses import course
from .follow import Follower, heading_of
from .planner import by_hand, learned, plan, shortest
from .walk import has_fallen, walk

MODELS = Path(__file__).parent.parent / 'models'
PLANNERS = ('shortest', 'by_hand', 'learned', 'by_hand at 0.6', 'learned at 0.6')
# The last pair walks at one and the same speed, so that only the way differs.
PAIRS = (('learned', 'shortest'), ('learned', 'by_hand'), ('learned at 0.6', 'by_hand at 0.6'))
NEAR = 0.5  # m from the goal
TIME = 60.0  # s
STUCK = 10.0  # s without getting 0.3 m further along the path

# Chosen on the courses 4000-4049 and then left alone. The rule was the same for all: the most
# arrivals, and among equals the least energy.
SETTINGS = {
    'shortest': {'speed': 1.0},
    'by_hand': {'speed': 0.5, 'step_weight': 20, 'slope_weight': 3, 'slip_weight': 10},
    'learned': {'energy_weight': 0.3, 'risk_weight': 1000, 'speeds': (0.5, 0.6, 0.8, 1.0)},
    'by_hand at 0.6': {'speed': 0.6, 'step_weight': 20, 'slope_weight': 3, 'slip_weight': 10},
    'learned at 0.6': {'energy_weight': 0.3, 'risk_weight': 300, 'speeds': (0.6,)},
}
EXAM = range(5000, 5100)


def make_plan(name, one, seed=0, settings=None):
    settings = SETTINGS[name] if settings is None else settings
    kind = name.split(' at ')[0]
    if kind == 'learned':
        import torch

        from .cost import load
        torch.set_num_threads(1)
        costs = learned(one, load(MODELS / 'cost.pt'), **settings)
    else:
        costs = {'shortest': shortest, 'by_hand': by_hand}[kind](one, **settings)
    return plan(costs, one.start, one.goal, seed)


def attempt(seed, name, settings=None, on_look=None, model=None):
    """One walk over one course; returns the result and the record."""
    import torch

    from .policy import Policy
    torch.set_num_threads(1)
    one = course(seed)
    way = make_plan(name, one, seed, settings)
    policy = Policy(MODELS / 'walk.pt', one.ground)
    follower = Follower(way.points, way.speeds)
    state = {'end': None, 'far': 0.0, 'since': 0.0}

    def look(model, data):
        policy.command = follower.command(data.qpos[:2], heading_of(data))
        if on_look:
            on_look(model, data)
        if has_fallen(data, one.ground):
            state['end'] = 'fallen'
        elif np.linalg.norm(data.qpos[:2] - one.goal) < NEAR:
            state['end'] = 'arrived'
        elif follower.done > state['far'] + 0.3:
            state['far'], state['since'] = follower.done, data.time
        elif data.time - state['since'] > STUCK:
            state['end'] = 'stuck'
        return state['end'] is not None

    first = way.points[1] - way.points[0]
    record = walk(policy, TIME, one.ground, model=model,
                  start=(*one.start, np.arctan2(first[1], first[0])), on_decision=look)
    length = float(np.linalg.norm(np.diff(way.points, axis=0), axis=1).sum())
    return {'seed': seed, 'planner': name, 'end': state['end'] or 'stuck', 'planned_m': length,
            'last_place': record.base[-1, :2].tolist(), **record.summary()}, record, way


def _job(job):
    return attempt(*job)[0]


def run(jobs, workers=10):
    with get_context('spawn').Pool(workers) as pool:
        return pool.map(_job, jobs, chunksize=1)


def interval(values, seed=0):
    """The 95 % interval of the mean, by drawing the courses again and again."""
    values = np.asarray(values, float)
    draws = np.random.default_rng(seed).integers(0, len(values), (10000, len(values)))
    return np.percentile(values[draws].mean(axis=1), (2.5, 97.5)).round(3).tolist()


def compare(results):
    """The table of the planners, and the learned one against each rival."""
    of = {name: {r['seed']: r for r in results if r['planner'] == name} for name in PLANNERS}
    table = {}
    for name, walks in of.items():
        walks = list(walks.values())
        table[name] = {
            **{end: sum(w['end'] == end for w in walks) for end in ('arrived', 'fallen', 'stuck')},
            'greatest_load': max(w['greatest_load'] for w in walks),
            'share_above_90_load': float(np.mean([w['share_above_90_load'] for w in walks])),
            'share_above_speed_limit': float(np.mean([w['share_above_speed_limit']
                                                      for w in walks])),
        }
    for own, rival in PAIRS:
        seeds = sorted(of[rival])
        ours, theirs = ([o[s] for s in seeds] for o in (of[own], of[rival]))
        more = [(a['end'] == 'arrived') - (b['end'] == 'arrived') for a, b in zip(ours, theirs)]
        both = [(a, b) for a, b in zip(ours, theirs) if a['end'] == b['end'] == 'arrived']
        entry = {'arrives_more_often': float(np.mean(more)), 'interval': interval(more),
                 'both_arrived': len(both)}
        for what in ('energy_J', 'time_s'):
            if both:
                # The mean of logarithms, so that twice as much and half as much cancel out.
                logs = [np.log(a[what] / b[what]) for a, b in both]
                entry[what] = {'change': float(np.expm1(np.mean(logs))),
                               'interval': np.expm1(interval(logs)).round(3).tolist()}
        table[f'{own} against {rival}'] = entry
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--first', type=int, required=True)
    parser.add_argument('--count', type=int, required=True)
    parser.add_argument('--jobs', type=int, default=10)
    parser.add_argument('--exam', action='store_true', help='allow the closed courses')
    options = parser.parse_args()
    if not options.exam and set(EXAM) & set(range(options.first, options.first + options.count)):
        parser.error('courses 5000-5099 are for the exam, once')
    options.folder.mkdir(parents=True, exist_ok=True)
    jobs = [(seed, name) for seed in range(options.first, options.first + options.count)
            for name in PLANNERS]
    results = run(jobs, options.jobs)
    table = compare(results)
    (options.folder / 'walks.json').write_text(json.dumps(results, indent=1) + '\n')
    (options.folder / 'table.json').write_text(json.dumps(table, indent=2) + '\n')
    print(json.dumps(table, indent=2))


if __name__ == '__main__':
    main()
