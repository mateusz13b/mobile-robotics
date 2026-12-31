"""How much does the chance in RRT* change the way? Ten seeds on each of 10 check courses.

    OMP_NUM_THREADS=1 python -m sure_footed.spread
"""

import json
from multiprocessing import get_context

import numpy as np

from .courses import course
from .planner import plan
from .trial import make_costs

SEEDS = 10


def spread(job):
    number, name = job
    one = course(number)
    costs = make_costs(name, one)
    prices = [plan(costs, one.start, one.goal, seed).cost for seed in range(SEEDS)]
    return name, float(np.std(prices) / np.mean(prices)), float(max(prices) / min(prices) - 1)


def main():
    names = ('shortest', 'by_hand', 'learned')
    with get_context('spawn').Pool(12) as pool:
        found = pool.map(spread, [(n, name) for name in names for n in range(4000, 4010)])
    print(json.dumps({name: {
        'standard_deviation': round(float(np.mean([f[1] for f in found if f[0] == name])), 4),
        'worst_against_best': round(float(np.median([f[2] for f in found if f[0] == name])), 4),
    } for name in names}, indent=2))


if __name__ == '__main__':
    main()
