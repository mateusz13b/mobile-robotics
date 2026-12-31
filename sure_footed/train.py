"""Teach the robot to walk: first on a level floor, then from there on rough ground.

    python -m sure_footed.train logs/flat --iterations 500
    python -m sure_footed.train logs/rough --rough --start logs/flat/model_499.pt \\
        --iterations 1500
"""

import argparse
from pathlib import Path

from rsl_rl.runners import OnPolicyRunner

from .env import WalkEnv
from .policy import LAYERS, save_network


def settings():
    """PPO with the usual numbers for walking robots."""
    shape = {'class_name': 'MLPModel', 'hidden_dims': list(LAYERS), 'activation': 'elu'}
    return {
        'num_steps_per_env': 24,
        'save_interval': 100,
        'obs_groups': {'actor': ['policy'], 'critic': ['critic']},
        'actor': {**shape, 'distribution_cfg': {'class_name': 'GaussianDistribution',
                                                  'init_std': 1.0}},
        'critic': dict(shape),
        'algorithm': {
            'class_name': 'PPO', 'num_learning_epochs': 5, 'num_mini_batches': 4,
            'clip_param': 0.2, 'gamma': 0.99, 'lam': 0.95, 'value_loss_coef': 1.0,
            'entropy_coef': 0.005, 'learning_rate': 1e-3, 'schedule': 'adaptive',
            'desired_kl': 0.01, 'max_grad_norm': 1.0,
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--rough', action='store_true')
    parser.add_argument('--start', help='a saved model to go on from')
    parser.add_argument('--iterations', type=int, required=True)
    parser.add_argument('--robots', type=int, default=4096)
    parser.add_argument('--seed', type=int, default=0)
    options = parser.parse_args()

    env = WalkEnv(options.robots, options.rough, options.seed)
    runner = OnPolicyRunner(env, settings(), log_dir=str(options.folder), device=env.device)
    if options.start:
        runner.load(options.start)
        runner.current_learning_iteration = None  # count from zero again
    runner.learn(options.iterations, init_at_random_ep_len=True)
    save_network(options.folder / f'model_{options.iterations - 1}.pt',
                 options.folder / 'policy.pt')


if __name__ == '__main__':
    main()
