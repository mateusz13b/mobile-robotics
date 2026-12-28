import math

from cleaner_app.robot.kinematics import Twist2D


class CommandMux:
    """Only a fresh command from the selected source reaches the robot."""

    def __init__(self, timeout=.3, initial_mode='auto', max_linear=.6, max_angular=1.5):
        if timeout <= 0 or max_linear <= 0 or max_angular <= 0:
            raise ValueError('Limits and timeout must be positive')
        self.timeout, self.max_linear, self.max_angular = timeout, max_linear, max_angular
        self._commands = {}
        self.mode = 'stop'
        self.set_mode(initial_mode)

    def set_mode(self, mode):
        if mode not in ('manual','auto','stop'):
            raise ValueError('Mode must be manual, auto, or stop')
        # Every transition invalidates prior commands; selecting auto cannot
        # resume a velocity left over from an earlier navigation session.
        self._commands.clear()
        self.mode = mode

    def update(self, source, linear, angular, now):
        if source not in ('manual','auto'):
            raise ValueError('Unknown command source')
        if not all(math.isfinite(v) for v in (linear, angular, now)):
            raise ValueError('Commands and timestamps must be finite')
        if source != self.mode:
            return
        self._commands[source] = (Twist2D(max(-self.max_linear,min(self.max_linear,linear)),
                                                max(-self.max_angular,min(self.max_angular,angular))),now)

    def output(self, now):
        if not math.isfinite(now):
            return Twist2D()
        command = self._commands.get(self.mode)
        if command is None or now-command[1] > self.timeout or now < command[1]:
            return Twist2D()
        return command[0]

    def stop(self):
        self.set_mode('stop')
