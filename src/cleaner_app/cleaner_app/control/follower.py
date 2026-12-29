import math

from cleaner_app.robot.kinematics import Twist2D, wrap_angle


CORNER = .02  # m; how close to pass a corner, the reserve the planner keeps for tracking
ALIGNED = .05  # rad; the robot turns on the spot while its heading is further off


class PathFollower:
    """Stop-turn-drive follower with bounded speeds and tracking correction.

    The route consists of collision-checked straight segments. Translating only
    after aligning avoids cutting inside a corner. A small proportional
    correction during translation removes the rest; the ROS executor validates the
    resulting short arc against the inflated map before forwarding commands.
    """

    def __init__(self, max_linear=.6, max_angular=1.5, tolerance=.08):
        if min(max_linear,max_angular,tolerance) <= 0:
            raise ValueError('Follower limits must be positive')
        self.max_linear, self.max_angular, self.tolerance = max_linear,max_angular,tolerance
        self.path = []
        self.index = 0
        self.done = False

    def set_path(self, path):
        if not path or any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in path):
            raise ValueError('Path must contain finite XY points')
        self.path = [tuple(p) for p in path]
        self.index = 0
        self.done = False

    def cancel(self):
        self.path = []
        self.index = 0
        self.done = False

    def command(self, pose):
        if not self.path or self.done:
            return Twist2D()
        while self.index < len(self.path):
            target = self.path[self.index]
            distance = math.hypot(target[0]-pose.x,target[1]-pose.y)
            # Tight tolerance at corners prevents jumping across an obstacle;
            # the configured tolerance applies only to the final target.
            tolerance = self.tolerance if self.index == len(self.path)-1 else min(CORNER,self.tolerance)
            if distance > tolerance:
                break
            self.index += 1
        if self.index == len(self.path):
            self.done = True
            return Twist2D()
        heading = math.atan2(target[1]-pose.y,target[0]-pose.x)
        error = wrap_angle(heading-pose.yaw)
        angular = max(-self.max_angular,min(self.max_angular,3.0*error))
        if abs(error) > ALIGNED:
            return Twist2D(0.0,angular)
        return Twist2D(min(self.max_linear,4*distance),angular)
