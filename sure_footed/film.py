"""Films of a walk. Needs the looks (python -m sure_footed.model) and MUJOCO_GL=egl.

    python -m sure_footed.film motors results/motors.gif --seed 7
    python -m sure_footed.film planners results/planners.gif --seed 7
"""

import argparse

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from .courses import LENGTH, WIDTH, course  # noqa: E402
from .model import JOINTS, build, limits  # noqa: E402
from .plots import FAINT, GROUND, LIMIT, LINE, smooth  # noqa: E402
from .trial import attempt  # noqa: E402

FRAMES = 12.5  # a second
COLOURS = {'shortest': '#c0392b', 'by_hand': '#d68910', 'learned': '#1e8449'}
LABELS = {'shortest': 'shortest way', 'by_hand': 'hand-made rules', 'learned': 'learned cost'}


class Camera:
    """Takes a picture of the robot from the side it walks along."""

    def __init__(self, model, width, height, distance=2.4):
        model.vis.headlight.ambient[:] = 0.35
        self.renderer = mujoco.Renderer(model, height, width)
        self.camera = mujoco.MjvCamera()
        self.camera.distance, self.camera.elevation, self.camera.azimuth = distance, -22, 115
        self.pictures, self.times = [], []
        self.option = mujoco.MjvOption()

    def look(self, model, data):
        if data.time + 1e-9 < len(self.pictures) / FRAMES:
            return
        self.camera.lookat[:] = data.qpos[:3]
        self.renderer.update_scene(data, self.camera, self.option)
        self.pictures.append(self.renderer.render())
        self.times.append(data.time)


def filmed(seed, planner, width, height):
    one = course(seed)
    model = build(one.ground, looks=True)
    camera = Camera(model, width, height)
    result, record, way = attempt(seed, planner, on_look=camera.look, model=model)
    camera.renderer.close()
    return result, record, way, camera


def save(pictures, path, seconds=1 / FRAMES):
    """A GIF whose pictures share one palette, so that nothing flickers."""
    sample = Image.fromarray(np.concatenate([np.asarray(p) for p in
                                             pictures[::max(len(pictures) // 8, 1)]]))
    palette = sample.quantize(128)
    frames = [p.quantize(palette=palette, dither=Image.Dither.NONE) for p in pictures]
    frames[0].save(path, save_all=True, append_images=frames[1:],
                   duration=round(1000 * seconds), loop=0, optimize=True)


def motors(seed, path, planner='learned', longest=14):
    """The robot above; torque, speed and acceleration of one leg below, moving in time."""
    result, record, _, camera = filmed(seed, planner, 860, 400)
    step = float(np.mean(np.diff(record.time)))
    rows = (('torque, N·m', record.torque, limits()['effort']),
            ('speed, rad/s', record.velocity, limits()['velocity']),
            ('acceleration,\nrad/s²', smooth(record.acceleration, step), None))
    figure, axes = plt.subplots(4, 3, figsize=(8.6, 4.4), dpi=100, sharex=True,
                                height_ratios=(3, 3, 3, 1.2), layout='constrained')
    lines = []
    for column, part in enumerate(('hip', 'thigh', 'calf')):
        i = JOINTS.index(f'FL_{part}_joint')
        axes[0, column].set_title(f'front left {part}', fontsize=9)
        for row, (label, values, limit) in enumerate(rows):
            axis = axes[row, column]
            axis.plot(record.time, values[:, i], color=LINE, linewidth=0.9)
            if limit is not None:
                for sign in (-1, 1):
                    axis.axhline(sign * limit[i], color=LIMIT, linestyle='--', linewidth=0.9)
            if column == 0:
                axis.set_ylabel(label, fontsize=8)
        axes[3, column].fill_between(record.time, record.ground.min() - 0.05, record.ground,
                                     color=GROUND)
        axes[3, column].set_xlabel('time, s', fontsize=8)
        lines += [axis.axvline(0, color='black', linewidth=1) for axis in axes[:, column]]
    axes[3, 0].set_ylabel('ground, m', fontsize=8)
    for axis in axes.flat:
        axis.tick_params(labelsize=7)
        axis.grid(color=FAINT, alpha=0.4)
    pictures = []
    for time, picture in zip(camera.times, camera.pictures):
        if time > longest:
            break
        axes[0, 0].set_xlim(max(time - 3, 0), max(time - 3, 0) + 4)
        for line in lines:
            line.set_xdata([time, time])
        figure.canvas.draw()
        below = np.asarray(figure.canvas.buffer_rgba())[..., :3]
        pictures.append(Image.fromarray(np.concatenate((picture, below))))
    save(pictures, path)
    return result


def planners(seed, path):
    """The same course with the three planners side by side, and the three ways on the map."""
    runs = {name: filmed(seed, name, 320, 240) for name in LABELS}
    one = course(seed)
    figure, axis = plt.subplots(figsize=(9.6, 6.2), dpi=100, layout='constrained')
    box = (-LENGTH / 2, LENGTH / 2, -WIDTH / 2, WIDTH / 2)
    axis.imshow(one.ground.heights, origin='lower', extent=box, cmap='Greys', vmin=0, vmax=0.7)
    axis.contourf(one.ground.friction < 0.45, levels=[0.5, 1.5], origin='lower', extent=box,
                  colors=['#5dade2'], alpha=0.35)
    axis.plot(*one.goal, marker='*', color='black', markersize=16)
    dots, trails = {}, {}
    for name, (_, _, way, _) in runs.items():
        axis.plot(*way.points.T, color=COLOURS[name], linestyle=':', linewidth=1.5)
        trails[name], = axis.plot([], [], color=COLOURS[name], linewidth=2.5,
                                  label=LABELS[name])
        dots[name], = axis.plot([], [], 'o', color=COLOURS[name], markersize=9)
    axis.legend(loc='upper center', ncols=3, bbox_to_anchor=(0.5, 1.09), frameon=False)
    axis.set(xlabel='m', ylabel='m')
    count = max(len(run[3].pictures) for run in runs.values())
    pictures = []
    for i in range(0, count + 12, 2):
        views = []
        for name, (result, record, _, camera) in runs.items():
            last = min(i, len(camera.pictures) - 1)
            view = Image.fromarray(camera.pictures[last])
            draw = ImageDraw.Draw(view)
            text = LABELS[name] + (f': {result["end"]}' if i >= last + 1 else '')
            draw.rectangle((0, 0, 320, 18), fill=COLOURS[name])
            draw.text((6, 3), text, fill='white')
            views.append(np.asarray(view))
            walked = record.time <= camera.times[last]
            trails[name].set_data(*record.base[walked][::25, :2].T)
            dots[name].set_data(*record.base[walked][-1:, :2].T)
        figure.canvas.draw()
        below = np.asarray(figure.canvas.buffer_rgba())[..., :3]
        pictures.append(Image.fromarray(np.concatenate((np.concatenate(views, axis=1), below))))
    save(pictures, path)
    return {name: run[0]['end'] for name, run in runs.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('what', choices=('motors', 'planners'))
    parser.add_argument('path')
    parser.add_argument('--seed', type=int, required=True)
    options = parser.parse_args()
    print({'motors': motors, 'planners': planners}[options.what](options.seed, options.path))


if __name__ == '__main__':
    main()
