"""Turns the verdicts of a series into a table."""
import csv
from dataclasses import dataclass
import io
from statistics import median


@dataclass(frozen=True)
class Kidnapping:
    name: str  # of the localization
    seed: int
    number: int
    space: str  # where the robot was put, empty for a doorway
    twin: bool  # whether another room looks the same
    recovered: bool
    seconds: float
    error: float  # m
    sure_but_wrong: float  # s


def summary(kidnappings):
    """Return a table in Markdown with a line for every localization, in order of appearance."""
    lines = ['| Localization | Found itself | In twin rooms | Time, median (longest) | '
             'Error, median | Sure but wrong |', '| --- | --- | --- | --- | --- | --- |']
    for name in dict.fromkeys(k.name for k in kidnappings):
        runs = [k for k in kidnappings if k.name == name]
        found = [k for k in runs if k.recovered]
        twins = [k for k in runs if k.twin]
        time = error = '-'
        if found:
            seconds = [k.seconds for k in found]
            time = f'{median(seconds):.1f} s ({max(seconds):.1f})'
            error = f'{median(k.error for k in found) * 100:.1f} cm'
        lines.append(
            f'| {name} | {len(found)} of {len(runs)} | '
            f'{sum(k.recovered for k in twins)} of {len(twins)} | {time} | {error} | '
            f'{sum(k.sure_but_wrong for k in runs) / len(runs):.1f} s |')
    return '\n'.join(lines) + '\n'


def table(kidnappings):
    """Return all kidnappings as CSV."""
    text = io.StringIO()
    rows = csv.writer(text, lineterminator='\n')
    rows.writerow(['localization', 'seed', 'kidnapping', 'space', 'twin', 'recovered',
                   'seconds', 'error_m', 'sure_but_wrong_s'])
    for k in kidnappings:
        rows.writerow([k.name, k.seed, k.number, k.space, int(k.twin), int(k.recovered),
                       *(f'{v:.2f}' if v < float('inf') else '' for v in (k.seconds, k.error)),
                       f'{k.sure_but_wrong:.2f}'])
    return text.getvalue()
