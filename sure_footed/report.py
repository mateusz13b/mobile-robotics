"""Record a walk and write its numbers and pictures: python -m sure_footed.report results/stand"""

import argparse
import json
from pathlib import Path

from .plots import save_all
from .walk import stand, walk


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--seconds', type=float, default=4)
    options = parser.parse_args()
    options.folder.mkdir(parents=True, exist_ok=True)
    record = walk(stand, options.seconds)
    record.save(options.folder / 'record.npz')
    save_all(record, options.folder)
    summary = json.dumps(record.summary(), indent=2)
    (options.folder / 'summary.json').write_text(summary + '\n')
    print(summary)


if __name__ == '__main__':
    main()
