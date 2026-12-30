"""The motors: what the joints are asked for and what a real motor can give.

Works on NumPy arrays and on Torch tensors, so that the training on the GPU and the exam on the
CPU share the same motor.
"""

STIFFNESS = 35.0  # N·m/rad
DAMPING = 0.5  # N·m·s/rad


def available(velocity, effort, speed):
    """The least and the greatest torque a motor can give while turning at `velocity`.

    The URDF gives only the two ends: the greatest torque and the greatest speed. The straight
    line between them is an assumption. A motor that brakes always has its whole torque.
    """
    share = velocity / speed
    greatest = effort * (1 - share).clip(0, 1)
    least = -effort * (1 + share).clip(0, 1)
    return least, greatest


def torque(target, position, velocity, effort, speed):
    """The torque that pulls the joints to `target`, cut to what the motors can give."""
    wanted = STIFFNESS * (target - position) - DAMPING * velocity
    least, greatest = available(velocity, effort, speed)
    return wanted.clip(least, greatest)
