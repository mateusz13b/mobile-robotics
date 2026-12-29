"""One delivery in Gazebo, with people and with the plugins of this project."""
import json
import os
import subprocess


def test_delivers_without_touching_anybody(tmp_path):
    subprocess.run(
        ['ros2', 'run', 'courier_sim', 'trial', '--seed', '0', '--driver', 'own',
         '--deliveries', '1', '--out', str(tmp_path), '--domain', str(1 + os.getpid() % 90)],
        check=True, timeout=400)
    verdict, = json.loads((tmp_path / '0_own.json').read_text())['verdicts']
    assert verdict['delivered']
    assert verdict['touches'] == 0
