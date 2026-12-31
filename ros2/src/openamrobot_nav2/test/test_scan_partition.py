# SPDX-License-Identifier: MIT
"""Check run-specific Gazebo partitions without launching ROS or Gazebo."""

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


class TestScanPartition(unittest.TestCase):
    """Exercise the actual runner with a stubbed pre-launch environment."""

    def setUp(self):
        """Prepare isolated paths and stop the runner before launch."""
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.runner = Path(__file__).parent / 'scan_orientation' / 'run-case.sh'
        self.bin = self.root / 'bin'
        self.bin.mkdir()
        # The existing busy-domain test covers real locking. Here only the
        # partition assignment is under test; no DDS discovery is performed.
        self.stub('flock', 'test "$*" = "-n 9"')
        self.stub('timeout', 'test "$*" = "8s python3 -" || exit 99\ncat >/dev/null')
        # Observe the inherited environment at the first package query and
        # deliberately stop, before model generation or any simulator launch.
        self.stub('ros2', 'test "$1" = pkg && test "$2" = prefix || exit 99\n'
                  'printf "partition=%s domain=%s\\n" "$GZ_PARTITION" "$ROS_DOMAIN_ID"\n'
                  'exit 20')
        for tool in ('gz', 'xacro'):
            self.stub(tool, 'exit 99')

    def stub(self, name, body):
        """Write an executable test double."""
        path = self.bin / name
        path.write_text('#!/bin/sh\n' + body + '\n')
        path.chmod(0o700)

    def partition(self, parent, domain, case):
        """Return the partition observed at the first package query."""
        root = self.root / parent / 'test_scan_orientation_sim0'
        result = subprocess.run(
            ['bash', self.runner.resolve(), root, case],
            env=dict(os.environ, PATH=f'{self.bin}:/usr/bin:/bin',
                     SCAN165_DOMAIN_ID=str(domain),
                     GZ_PARTITION='inherited-partition'),
            capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 20, result.stdout + result.stderr)
        lines = [line for line in result.stdout.splitlines()
                 if line.startswith('partition=')]
        self.assertEqual(len(lines), 1, result.stdout + result.stderr)
        partition, actual_domain = lines[0].split()
        self.assertEqual(actual_domain, f'domain={domain}')
        self.assertFalse((root / 'inputs').exists())
        return partition.removeprefix('partition=')

    def test_parallel_sessions_with_same_tmp_path_name(self):
        """Different pytest parents must not share a Gazebo partition."""
        with ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(self.partition, 'pytest-1', 95, 'original')
            second = pool.submit(self.partition, 'pytest-2', 96, 'original')
            partitions = (first.result(), second.result())
        self.assertNotEqual(*partitions)
        for partition in partitions:
            self.assertRegex(partition, r'^openamr165-sim-[0-9a-f]{32}-original$')

    def test_sequential_sessions_on_same_domain(self):
        """Repeating a case on the same domain must also use a fresh partition."""
        first = self.partition('pytest-1', 95, 'yaw-zero')
        second = self.partition('pytest-2', 95, 'yaw-zero')
        self.assertNotEqual(first, second)
        for partition in (first, second):
            self.assertRegex(partition, r'^openamr165-sim-[0-9a-f]{32}-yaw-zero$')
