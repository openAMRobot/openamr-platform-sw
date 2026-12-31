# SPDX-License-Identifier: MIT
"""
Check LiDAR orientation in headless simulation (#165).

From a sourced Jazzy workspace with Gazebo EGL,
Nav2 and the clearance_trials, perception, gazebo and nav2 packages built:

python3 ros2/src/openamrobot_nav2/test/test_scan_orientation_sim.py

Append --yaw-zero for the negative control. Exit 0 GREEN, 10 direction
failure, 20 BLOCKED, 30 ERROR. Keep the printed evidence directory.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile


def run(output, mutant=False):
    helpers = Path(__file__).resolve().parent / 'scan_orientation'
    case = 'yaw-zero' if mutant else 'original'
    print(output, flush=True)
    try:
        with (output / 'simulation.log').open('w') as log:
            sim = subprocess.run(['timeout', '-k', '10', '240', 'bash',
                                  helpers / 'run-case.sh', output, case],
                                 stdout=log, stderr=subprocess.STDOUT)
        print('simulation', sim.returncode, flush=True)
        if sim.returncode:
            return 20 if sim.returncode in (20, 124, 127, 143) else 30
        with (output / 'result.json').open('w') as result:
            check = subprocess.run([sys.executable, helpers / 'assess.py', output / 'runs' / case,
                                    '--mount', '0' if mutant else '180'],
                                   stdout=result, timeout=30)
        report = json.loads((output / 'result.json').read_text())
        print(report['verdict'], report.get('metrics', report.get('reason')))
        return check.returncode if check.returncode in (0, 10, 20, 30) else 30
    except (subprocess.TimeoutExpired, OSError, ValueError, KeyError) as error:
        print(error)
        return 30


def test_scan_orientation_sim(tmp_path):
    assert run(tmp_path) == 0


def test_scan_orientation_yaw_zero(tmp_path):
    """Require the expected direction failure on the generated yaw-zero model."""
    assert run(tmp_path, mutant=True) == 10
    report = json.loads((tmp_path / 'result.json').read_text())
    assert report['verdict'] == 'RED'
    assert report['expected_yaw_zero_signature'] is True


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--yaw-zero', action='store_true')
    parser.add_argument('--output', type=Path, help='parent directory for a fresh run')
    args = parser.parse_args()
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix='scan165-', dir=args.output)).resolve()
    sys.exit(run(output, args.yaw_zero))
