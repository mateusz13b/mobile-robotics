"""What the motors, the joints and the feet did during one walk."""

from dataclasses import asdict, dataclass, fields

import numpy as np

from .model import limits

GRAVITY = 9.81


@dataclass
class Record:
    """One row per step of the simulation; joints in the order of model.JOINTS."""

    time: np.ndarray  # s
    base: np.ndarray  # m, position of the body
    ground: np.ndarray  # m, height of the ground under the body
    position: np.ndarray  # rad
    velocity: np.ndarray  # rad/s
    acceleration: np.ndarray  # rad/s²
    torque: np.ndarray  # N·m
    foot_force: np.ndarray  # N
    mass: float  # kg

    def save(self, path):
        np.savez_compressed(path, **asdict(self))

    @classmethod
    def load(cls, path):
        with np.load(path) as file:
            return cls(**{f.name: file[f.name] for f in fields(cls)})

    @property
    def power(self):
        """Mechanical power of every motor, W."""
        return self.torque * self.velocity

    def summary(self):
        """The numbers of the walk."""
        step = float(np.mean(np.diff(self.time)))
        limit = limits()
        load = abs(self.torque) / limit['effort']
        speed = abs(self.velocity) / limit['velocity']
        # A motor does not get back the energy of braking, so only the positive work counts.
        energy = float(self.power.clip(min=0).sum() * step)
        distance = float(np.linalg.norm(np.diff(self.base[:, :2], axis=0), axis=1).sum())
        return {
            'time_s': float(self.time[-1] - self.time[0]),
            'distance_m': distance,
            'energy_J': energy,
            # Standing has no distance, so it has no cost of transport.
            'cost_of_transport': (energy / (float(self.mass) * GRAVITY * distance)
                                  if distance > 0.5 else None),
            'rms_torque_Nm': np.sqrt((self.torque ** 2).mean(axis=0)).tolist(),
            'greatest_load': float(load.max()),
            'share_above_90_load': float((load > 0.9).mean()),
            'greatest_speed': float(speed.max()),
            'share_above_speed_limit': float((speed > 1).mean()),
            'greatest_foot_force_N': float(self.foot_force.max()),
        }
