"""Pictures of a recorded walk."""

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .model import JOINTS, LEGS, limits  # noqa: E402
from .motor import available  # noqa: E402

LINE, FAINT, LIMIT, GROUND = '#2a5d9f', '#b5c7de', '#c0392b', '#8d8172'
PARTS = ('hip', 'thigh', 'calf')
LEG_NAMES = {'FL': 'front left', 'FR': 'front right', 'RL': 'rear left', 'RR': 'rear right'}


def smooth(values, step, seconds=0.04):
    """A moving mean over `seconds`."""
    width = max(round(seconds / step), 1)
    window = np.ones(width) / width
    count = np.convolve(np.ones(len(values)), window, 'same')
    return np.apply_along_axis(lambda v: np.convolve(v, window, 'same') / count, 0, values)


def joints(record, values, label, limit=None, raw=None):
    """Twelve small windows, a leg per column, and the ground below them."""
    figure, axes = plt.subplots(4, 4, figsize=(13, 8), sharex=True, layout='constrained',
                                height_ratios=(3, 3, 3, 1))
    for row, part in enumerate(PARTS):
        for column, leg in enumerate(LEGS):
            axis, i = axes[row, column], JOINTS.index(f'{leg}_{part}_joint')
            if raw is not None:
                axis.plot(record.time, raw[:, i], color=FAINT, linewidth=0.6)
            axis.plot(record.time, values[:, i], color=LINE, linewidth=1)
            if limit is not None:
                for sign in (-1, 1):
                    axis.axhline(sign * limit[i], color=LIMIT, linestyle='--', linewidth=1)
            if row == 0:
                axis.set_title(LEG_NAMES[leg])
            if column:
                axis.sharey(axes[row, 0])
                axis.tick_params(labelleft=False)
            else:
                axis.set_ylabel(part)
            axis.grid(alpha=0.25)
    for column, axis in enumerate(axes[3]):
        axis.fill_between(record.time, record.ground.min() - 0.02, record.ground, color=GROUND)
        axis.set_xlabel('time, s')
        axis.set_ylim(record.ground.min() - 0.02, record.ground.max() + 0.05)
        if column:
            axis.tick_params(labelleft=False)
        else:
            axis.set_ylabel('ground, m')
    figure.suptitle(label + ('' if limit is None else ' (dashed: limit of the real robot)'))
    return figure


def torques(record):
    return joints(record, record.torque, 'Torque of every motor, N·m', limits()['effort'])


def velocities(record):
    return joints(record, record.velocity, 'Speed of every joint, rad/s', limits()['velocity'])


def accelerations(record):
    step = float(np.mean(np.diff(record.time)))
    return joints(record, smooth(record.acceleration, step),
                  'Acceleration of every joint, rad/s² (smoothed; pale: as simulated)',
                  raw=record.acceleration)


def foot_forces(record):
    """How hard every foot presses on the ground."""
    figure, axes = plt.subplots(4, 1, figsize=(11, 7), sharex=True, sharey=True,
                                layout='constrained')
    for i, (axis, leg) in enumerate(zip(axes, LEGS)):
        force = record.foot_force[:, i]
        axis.plot(record.time, force, color=LINE, linewidth=1)
        axis.fill_between(record.time, 0, 1, where=force > 1, color=FAINT, alpha=0.5,
                          transform=axis.get_xaxis_transform(), linewidth=0)
        axis.set_ylabel(LEG_NAMES[leg])
    axes[-1].set_xlabel('time, s')
    figure.suptitle('Force of every foot on the ground, N (shaded: the foot touches it)')
    return figure


def motor_range(record):
    """Torque against speed, inside the borders of the motor."""
    figure, axes = plt.subplots(1, 3, figsize=(13, 4.2), layout='constrained')
    limit = limits()
    for column, (axis, part) in enumerate(zip(axes, PARTS)):
        these = [JOINTS.index(f'{leg}_{part}_joint') for leg in LEGS]
        effort, speed = limit['effort'][column], limit['velocity'][column]
        velocity, torque = record.velocity[:, these].ravel(), record.torque[:, these].ravel()
        outside = abs(velocity) > speed
        axis.scatter(velocity[~outside], torque[~outside], s=2, color=LINE, alpha=0.3)
        axis.scatter(velocity[outside], torque[outside], s=6, color=LIMIT)
        line = np.linspace(-speed, speed, 200)
        for border in available(line, effort, speed):
            axis.plot(line, border, color=LIMIT, linestyle='--', linewidth=1)
        axis.set(title=part, xlabel='speed, rad/s')
        axis.grid(alpha=0.25)
    axes[0].set_ylabel('torque, N·m')
    figure.suptitle('Torque and speed together (dashed: what the motor can give)')
    return figure


def power(record):
    """The mechanical power of all motors together."""
    figure, axis = plt.subplots(figsize=(11, 3.5), layout='constrained')
    axis.plot(record.time, record.power.clip(min=0).sum(axis=1), color=LINE, linewidth=1)
    axis.set(xlabel='time, s', ylabel='W', title='Mechanical power of all motors, driving only')
    axis.grid(alpha=0.25)
    return figure


def heating(record):
    """The effective torque of every motor; the heat grows with its square."""
    figure, axis = plt.subplots(figsize=(11, 3.5), layout='constrained')
    axis.bar([name.removesuffix('_joint').replace('_', '\n') for name in JOINTS],
             record.summary()['rms_torque_Nm'], color=LINE)
    axis.set(ylabel='N·m', title='Root mean square torque of every motor')
    return figure


PLOTS = {f.__name__: f for f in (torques, velocities, accelerations, foot_forces, motor_range,
                                 power, heating)}


def save_all(record, folder):
    """Save every picture as a PNG."""
    for name, draw in PLOTS.items():
        figure = draw(record)
        figure.savefig(folder / f'{name}.png', dpi=110)
        plt.close(figure)
