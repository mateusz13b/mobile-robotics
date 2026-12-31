"""Teach the cost network, and compare it with what a person would look at.

    python -m sure_footed.train_cost models/cost.pt --train a.npz b.npz --test c.npz
"""

import argparse
import json

import numpy as np
import torch
from torch.nn import functional

from .cost import CostNetwork, features, hand_features


def read(paths):
    parts = [np.load(path) for path in paths]
    return {name: np.concatenate([part[name] for part in parts]).astype(np.float32)
            for name in parts[0].files}


def loss_of(network, seen, wanted, failed):
    out = network(seen)
    passed = 1 - failed
    logs = (out[:, :2] - wanted).square().sum(dim=1) * passed
    return logs.sum() / passed.sum() + functional.binary_cross_entropy_with_logits(
        out[:, 2], failed)


def fit(data, epochs, device):
    seen = torch.as_tensor(features(data['heights'], data['friction'], data['speed'])).to(device)
    wanted = torch.as_tensor(np.log(np.stack((data['time'], data['energy'].clip(0.1)), 1))
                             ).to(device)
    failed = torch.as_tensor(data['failed']).to(device)
    network = CostNetwork().to(device)
    optimizer = torch.optim.AdamW(network.parameters(), lr=2e-3, weight_decay=1e-4)
    batches = len(seen) // 4096
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 2e-3, total_steps=epochs * batches)
    for _ in range(epochs):
        order = torch.randperm(len(seen), device=device)
        for batch in order[:batches * 4096].view(batches, 4096):
            optimizer.zero_grad()
            loss_of(network, seen[batch], wanted[batch], failed[batch]).backward()
            optimizer.step()
            schedule.step()
    return network.cpu().eval()


def ranking(score, failed):
    """The chance that a failed stretch has a higher score than a passed one (0.5 is guessing)."""
    order = np.argsort(np.argsort(score, kind='stable'), kind='stable') + 1.0
    bad = failed > 0.5
    n, m = bad.sum(), (~bad).sum()
    return float((order[bad].sum() - n * (n + 1) / 2) / (n * m))


def explained(prediction, truth):
    return float(1 - ((prediction - truth) ** 2).mean() / truth.var())


def by_hand(train, test):
    """The best a straight formula of step, slope and speed can do."""
    def table(data):
        step, slope = hand_features(data['heights'])
        return np.stack((np.ones_like(step), step, slope, step ** 2, slope ** 2, data['speed'],
                         1 / data['speed']), axis=1).astype(float)
    a, b = table(train), table(test)
    answers = {}
    good = train['failed'] < 0.5
    for name in ('time', 'energy'):
        answers[name] = b @ np.linalg.lstsq(a[good], np.log(train[name][good].clip(0.1)),
                                            rcond=None)[0]
    answers['risk'] = b @ np.linalg.lstsq(a, train['failed'].astype(float), rcond=None)[0]
    return answers


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('output')
    parser.add_argument('--train', nargs='+', required=True)
    parser.add_argument('--test', nargs='+', required=True)
    parser.add_argument('--epochs', type=int, default=30)
    options = parser.parse_args()
    torch.manual_seed(0)
    train, test = read(options.train), read(options.test)
    network = fit(train, options.epochs, 'cuda' if torch.cuda.is_available() else 'cpu')
    torch.save(network.state_dict(), options.output)

    seconds, joules, risk = network.predict(
        features(test['heights'], test['friction'], test['speed']))
    hand = by_hand(train, test)
    good = test['failed'] < 0.5
    true_time, true_energy = (np.log(test[n][good].clip(0.1)) for n in ('time', 'energy'))
    print(json.dumps({
        'stretches': {'train': len(train['time']), 'test': len(test['time'])},
        'failed': float(test['failed'].mean()), 'predicted_to_fail': float(risk.mean()),
        'risk_ranking': {'network': ranking(risk, test['failed']),
                         'by_hand': ranking(hand['risk'], test['failed'])},
        'time_explained': {'network': explained(np.log(seconds[good]), true_time),
                           'by_hand': explained(hand['time'][good], true_time)},
        'energy_explained': {'network': explained(np.log(joules[good]), true_energy),
                             'by_hand': explained(hand['energy'][good], true_energy)},
    }, indent=2))


if __name__ == '__main__':
    main()
