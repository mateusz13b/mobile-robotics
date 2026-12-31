"""Record a walk and write its numbers and pictures.

    python -m sure_footed.report results/stand
    python -m sure_footed.report results/walk --policy models/walk.pt --speed 0.8
"""

import argparse
import json
from pathlib import Path

from .plots import save_all
from .terrain import flat
from .walk import stand, walk


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--seconds', type=float, default=4)
    parser.add_argument('--policy')
    parser.add_argument('--speed', type=float, default=0.6)
    options = parser.parse_args()
    options.folder.mkdir(parents=True, exist_ok=True)
    ground = flat(30)
    controller = stand
    if options.policy:
        from .policy import Policy
        controller = Policy(options.policy, ground, (options.speed, 0, 0))
    record = walk(controller, options.seconds, ground)
    record.save(options.folder / 'record.npz')
    save_all(record, options.folder)
    summary = json.dumps(record.summary(), indent=2)
    (options.folder / 'summary.json').write_text(summary + '\n')
    print(summary)


if __name__ == '__main__':
    main()
