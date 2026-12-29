"""Turns the verdicts of a series into a table."""
import csv
from dataclasses import asdict, dataclass
import io
from statistics import median

from courier_sim.judge import CLOSE


@dataclass(frozen=True)
class Delivery:
    driver: str
    seed: int
    number: int
    delivered: bool
    seconds: float
    closest: float
    close: float
    touches: int
    aside: int
    stopped: int


def summary(deliveries):
    """Return a table in Markdown with a line for every driver, in order of appearance."""
    lines = [f'| Driver | Delivered | Touched somebody | Closer than {CLOSE} m, moving | '
             'Had to step aside | Had to stop | Closest, median | Time, median (longest) |',
             '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for driver in dict.fromkeys(d.driver for d in deliveries):
        runs = [d for d in deliveries if d.driver == driver]
        done = [d.seconds for d in runs if d.delivered]
        time = f'{median(done):.0f} s ({max(done):.0f})' if done else '-'
        lines.append(
            f'| {driver} | {len(done)} of {len(runs)} | {sum(d.touches for d in runs)} | '
            f'{sum(d.close for d in runs) / len(runs):.1f} s per delivery | '
            f'{sum(d.aside for d in runs)} | {sum(d.stopped for d in runs)} | '
            f'{median(d.closest for d in runs):.2f} m | {time} |')
    return '\n'.join(lines) + '\n'


def table(deliveries):
    """Return all deliveries as CSV."""
    text = io.StringIO()
    rows = csv.DictWriter(text, list(Delivery.__dataclass_fields__), lineterminator='\n')
    rows.writeheader()
    for d in deliveries:
        rows.writerow({k: f'{v:.2f}' if isinstance(v, float) else int(v) if isinstance(v, bool)
                       else v for k, v in asdict(d).items()})
    return text.getvalue()
