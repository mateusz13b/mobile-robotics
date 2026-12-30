"""One walk of one robot on the CPU, with everything recorded."""

import mujoco
import numpy as np

from . import motor
from .model import LEGS, STANDING, build, limits, standing
from .record import Record

STEPS_PER_DECISION = 5  # 50 decisions a second


def stand(data):
    """The simplest controller: keep the standing pose."""
    return STANDING


def walk(controller, seconds, terrain=None, model=None, on_decision=None):
    """Run `controller`, which turns the state into the wanted angles of the joints."""
    model = model or build(terrain)
    data = standing(model)
    if terrain is not None:
        data.qpos[2] += terrain.height(0, 0)
    mujoco.mj_forward(model, data)
    limit = limits()
    feet_sites = [model.site(f'{leg}_foot').id for leg in LEGS]
    feet_geoms = [model.geom(f'{leg}_foot').id for leg in LEGS]
    rows = []
    for step in range(round(seconds / model.opt.timestep)):
        if step % STEPS_PER_DECISION == 0:
            target = controller(data)
            if terrain is not None:
                feet = data.site_xpos[feet_sites]
                model.geom_friction[feet_geoms, 0] = terrain.grip(feet[:, 0], feet[:, 1])
            if on_decision:
                on_decision(model, data)
        data.ctrl[:] = motor.torque(target, data.qpos[7:], data.qvel[6:],
                                    limit['effort'], limit['velocity'])
        before = data.time, data.qpos.copy(), data.qvel.copy()
        mujoco.mj_step(model, data)
        # Torque, acceleration and force belong to the state before the step.
        rows.append((*before, data.qacc[6:].copy(), data.actuator_force.copy(),
                     data.sensordata.copy()))
    time, position, velocity, acceleration, torque, force = map(np.array, zip(*rows))
    ground = (np.zeros(len(time)) if terrain is None
              else terrain.height(position[:, 0], position[:, 1]))
    return Record(time, position[:, :3], ground, position[:, 7:], velocity[:, 6:], acceleration,
                  torque, force, float(model.body_mass.sum()))
