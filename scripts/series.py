#!/usr/bin/env python3
"""
Let the robot clean differently furnished houses on its own and judge every run.

Several houses run at once, each in a ROS domain of its own. A house counts as clean when all
rubbish is unloaded at the station and the robot touched nothing. Source the workspace first.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import math
import os
from pathlib import Path
import signal
from statistics import median
import subprocess
import sys

RADIUS = .25  # m, of the robot
FIRST_DOMAIN = 80
FIELDS = 'seed', 'state', 'seconds', 'metres', 'collected', 'unloads', 'skipped', 'clearance_m'


def watch(limit):
    """Follow the mission of this ROS domain to its end and print what became of it."""
    import numpy as np
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from cleaner_app.world.grid import GridMap
    from cleaner_interfaces.msg import Inventory, MissionStatus
    from nav_msgs.msg import OccupancyGrid, Odometry

    rclpy.init()
    node = rclpy.create_node('series')
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest, track = {}, []

    def on_odom(message):
        p = message.pose.pose.position
        if 'began' in latest:
            track.append((p.x, p.y))

    def on_status(message):
        latest['status'] = message
        if message.running:
            latest.setdefault('began', node.get_clock().now())

    def keep(name):
        return lambda message: latest.update({name: message})

    node.create_subscription(MissionStatus, '/mission/status', on_status, latched)
    node.create_subscription(Inventory, '/world/inventory', keep('inventory'), latched)
    node.create_subscription(OccupancyGrid, '/map', keep('map'), latched)
    node.create_subscription(Odometry, '/odom', on_odom, 50)

    def seconds(since):
        return (node.get_clock().now()-since).nanoseconds/1e9

    born = node.get_clock().now()
    while seconds(latest.get('began', born)) < limit:
        rclpy.spin_once(node, timeout_sec=.2)
        if 'began' in latest and not latest['status'].running:
            break
    if 'began' not in latest or not {'map', 'inventory'} <= latest.keys() or not track:
        sys.exit('the mission never began')
    info, inventory, status = latest['map'].info, latest['inventory'], latest['status']
    grid = GridMap(np.array(latest['map'].data).reshape(info.height, info.width) != 0,
                   info.resolution, info.origin.position.x, info.origin.position.y)
    print(json.dumps({
        'state': status.state if not status.running else 'OUT OF TIME',
        'seconds': round(seconds(latest['began'])),
        'metres': round(sum(math.dist(p, q) for p, q in zip(track, track[1:])), 1),
        'collected': inventory.collected_total,
        'unloads': '+'.join(map(str, inventory.unload_history)), 'skipped': status.skipped,
        'clearance_m': round(min(
            float(grid.clearance[grid.world_to_cell(*p)]) for p in track)-RADIUS, 3)}))


def end(process):
    for number, patience in ((signal.SIGINT, 10), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, number)
            process.wait(patience)
        except subprocess.TimeoutExpired:
            continue
        except ProcessLookupError:
            pass
        return


def clean(seed, domain, limit, out):
    env = {**os.environ, 'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1'}
    with open(out/f'{seed}.log', 'w') as log:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'cleaner_bringup', 'cleaning.launch.py', 'rviz:=false',
             f'seed:={seed}'], env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            judge = subprocess.run([sys.executable, __file__, '--watch', '--limit', str(limit)],
                                   env=env, capture_output=True, text=True, timeout=2*limit+60)
        finally:
            end(launch)
    if judge.returncode:
        run = {'seed': seed, 'state': 'NO RESULT: '+judge.stderr.strip()[-200:]}
    else:
        run = {'seed': seed, **json.loads(judge.stdout)}
    print(*run.values(), flush=True)
    return run


def is_clean(run):
    return run['state'] == 'COMPLETED' and not run['skipped'] and run['clearance_m'] > 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', default='1-6', help='such as 1-6')
    parser.add_argument('--parallel', type=int, default=5)
    parser.add_argument('--limit', type=float, default=600, help='s for one house')
    parser.add_argument('--out', type=Path, default=Path('results'), metavar='DIR')
    parser.add_argument('--watch', action='store_true', help=argparse.SUPPRESS)
    arguments = parser.parse_args()
    if arguments.watch:
        return watch(arguments.limit)
    first, _, last = arguments.seeds.partition('-')
    seeds = range(int(first), int(last or first)+1)
    arguments.out.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(arguments.parallel) as pool:
        runs = list(pool.map(lambda job: clean(
            job[1], FIRST_DOMAIN+job[0] % 20, arguments.limit, arguments.out), enumerate(seeds)))
    with open(arguments.out/'results.csv', 'w', newline='') as file:
        rows = csv.DictWriter(file, FIELDS, lineterminator='\n')
        rows.writeheader()
        rows.writerows(runs)
    good = [run for run in runs if is_clean(run)]
    print(f'clean: {len(good)} of {len(runs)}')
    if good:
        times = [run['seconds'] for run in good]
        print(f'time: median {median(times):.0f} s, longest {max(times)} s; '
              f'way: median {median(run["metres"] for run in good):.0f} m; '
              f'closest to anything: {min(run["clearance_m"] for run in good)*100:.1f} cm')
    sys.exit(len(good) < len(runs))


if __name__ == '__main__':
    main()
