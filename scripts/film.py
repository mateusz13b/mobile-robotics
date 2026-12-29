#!/usr/bin/env python3
"""Film one mission from above as a GIF. Source the workspace first."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

STATION = 2.5, 4.5
SCALE = 50  # pixels per metre
FLOOR, SOLID, ROBOT, RUBBISH, WAY, DOCK, TEXT = (
    (246, 244, 239), (52, 58, 66), (204, 48, 38), (240, 146, 30), (120, 170, 220),
    (46, 134, 90), (255, 255, 255))


def record(seed, limit):
    """Return the map and what was to be seen at every moment of the mission."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from cleaner_interfaces.msg import MissionStatus, WasteArray
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as Route

    rclpy.init()
    node = rclpy.create_node('film')
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest, moments = {}, []
    for name, kind, topic, quality in (
            ('map', OccupancyGrid, '/map', latched), ('odom', Odometry, '/odom', 10),
            ('waste', WasteArray, '/world/waste', latched), ('route', Route, '/planned_path', latched),
            ('status', MissionStatus, '/mission/status', latched)):
        node.create_subscription(
            kind, topic, lambda message, name=name: latest.update({name: message}), quality)

    def remember():
        if not {'odom', 'waste', 'status', 'map'} <= latest.keys():
            return
        pose, status = latest['odom'].pose.pose, latest['status']
        route = [(p.pose.position.x, p.pose.position.y)
                 for p in latest['route'].poses] if 'route' in latest else []
        moments.append((
            len(moments)*.1, (pose.position.x, pose.position.y,
                              2*math.atan2(pose.orientation.z, pose.orientation.w)),
            [(w.position.x, w.position.y, w.radius) for w in latest['waste'].items],
            route, status.state, status.load, status.capacity, status.collected_total))

    node.create_timer(.1, remember)
    while len(moments) < limit*10:
        rclpy.spin_once(node, timeout_sec=.2)
        if moments and moments[-1][4] == 'COMPLETED':
            break
    info = latest['map'].info
    return np.array(latest['map'].data).reshape(info.height, info.width) != 0, moments


def draw(floor, moment, trail, font):
    """Draw at twice the size and shrink, for smooth edges."""
    time, (x, y, heading), waste, route, state, load, capacity, collected = moment
    image, size = floor.copy(), 2*SCALE
    height = image.height
    pen = ImageDraw.Draw(image)

    def at(px, py):
        return px*size, height-py*size

    def disk(px, py, radius, colour):
        cx, cy = at(px, py)
        pen.ellipse((cx-radius*size, cy-radius*size, cx+radius*size, cy+radius*size), fill=colour)

    disk(*STATION, .34, DOCK)
    if len(trail) > 1:
        pen.line([at(*p) for p in trail], fill=(216, 210, 198), width=8, joint='curve')
    if state in ('NAVIGATING', 'RETURNING') and len(route) > 1:
        pen.line([at(*p) for p in route], fill=WAY, width=6, joint='curve')
    for px, py, radius in waste:
        disk(px, py, max(radius, .09), RUBBISH)
    disk(x, y, .25, ROBOT)
    pen.line([at(x, y), at(x+.22*math.cos(heading), y+.22*math.sin(heading))],
             fill=TEXT, width=8)
    pen.text((1.0*size, .22*size), f'{state.lower():<12} container {load}/{capacity}    '
             f'collected {collected}/{collected+len(waste)}    {time:.0f} s', TEXT, font=font)
    return image.resize((image.width//2, image.height//2), Image.LANCZOS)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--out', type=Path, default=Path('docs/cleaning.gif'))
    parser.add_argument('--speed', type=float, default=10, help='times real time')
    parser.add_argument('--limit', type=float, default=600, help='s')
    arguments = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID='79', ROS_LOCALHOST_ONLY='1')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'cleaner_bringup', 'cleaning.launch.py', 'rviz:=false',
         f'seed:={arguments.seed}'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    try:
        solid, moments = record(arguments.seed, arguments.limit)
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        launch.wait(15)
    pixels = np.where(np.flipud(solid)[..., None], SOLID, FLOOR).astype(np.uint8)
    shape = round(solid.shape[1]*.01*2*SCALE), round(solid.shape[0]*.01*2*SCALE)
    floor = Image.fromarray(cv2.resize(pixels, shape, interpolation=cv2.INTER_AREA))
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 34)
    step = max(1, round(arguments.speed))  # ten moments a second make ten frames a second
    chosen = [*range(0, len(moments), step), len(moments)-1]
    frames = [draw(floor, moments[i], [m[1][:2] for m in moments[:i+1:3]], font) for i in chosen]
    palette = frames[len(frames)//2].quantize(64)
    frames = [frame.quantize(palette=palette, dither=0) for frame in frames]
    arguments.out.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(arguments.out, save_all=True, append_images=frames[1:], loop=0, optimize=True,
                   duration=[100]*(len(frames)-1)+[3000])
    print(f'{arguments.out}: {len(frames)} frames, {moments[-1][0]:.0f} s, {moments[-1][4]}')


if __name__ == '__main__':
    main()
