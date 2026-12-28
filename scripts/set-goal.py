#!/usr/bin/env python3
"""Send a map-frame navigation action goal from x/y/yaw command-line values."""

import argparse
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions

from cleaner_interfaces.action import NavigateToPose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('x', type=float, help='Map x coordinate in metres')
    parser.add_argument('y', type=float, help='Map y coordinate in metres')
    parser.add_argument('yaw', nargs='?', default=0.0, type=float,
                        help='Target heading in radians (default: 0)')
    args = parser.parse_args()
    if not all(math.isfinite(value) for value in (args.x, args.y, args.yaw)):
        parser.error('Coordinates and yaw must be finite numbers')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('cleaner_goal_client')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    goal_handle = None
    last_feedback = [None, 0.0]

    def feedback(message):
        current = message.feedback
        now = time.monotonic()
        if current.state != last_feedback[0] or now - last_feedback[1] >= 1.0:
            print(f'{current.state}: {current.distance_remaining:.2f} m remaining', flush=True)
            last_feedback[:] = [current.state, now]

    try:
        if not client.wait_for_server(timeout_sec=10.0):
            print('Navigation action server is unavailable. Start the demo first.')
            return 2
        goal = NavigateToPose.Goal()
        goal.target.header.frame_id = 'map'
        goal.target.header.stamp = node.get_clock().now().to_msg()
        goal.target.pose.position.x = args.x
        goal.target.pose.position.y = args.y
        goal.target.pose.orientation.z = math.sin(args.yaw / 2.0)
        goal.target.pose.orientation.w = math.cos(args.yaw / 2.0)
        pending = client.send_goal_async(goal, feedback_callback=feedback)
        rclpy.spin_until_future_complete(node, pending)
        goal_handle = pending.result()
        if not goal_handle.accepted:
            print('Navigation goal was rejected. Check control mode and navigation status.')
            return 2
        print(f'Accepted target ({args.x:.2f}, {args.y:.2f}), yaw {args.yaw:.2f} rad.', flush=True)
        pending_result = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, pending_result)
        result = pending_result.result().result
        print(result.message)
        return 0 if result.success else 1
    except KeyboardInterrupt:
        if goal_handle is not None and goal_handle.accepted:
            cancel = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=3.0)
            print('Cancellation requested.')
        return 130
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
