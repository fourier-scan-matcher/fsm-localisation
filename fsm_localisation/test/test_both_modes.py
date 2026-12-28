# Copyright 2026 Alexandros Filotheou
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Both modes side by side, on a robot whose tree places the laser.

Both nodes run with the parameter files that the package ships, under the names
that those files give their topics. The robot's own tree says where the laser
sits on the robot, and the correcting node reads that place at every
correction. The odometry node publishes a transform for every matched scan. If
that transform placed the laser as well, the laser would have two parents, and
the correcting node could no longer find it on the robot.
"""

import unittest

from fsm_amelioration_test_support import (
    AmeliorationHarness,
    displaced,
    true_sensor_pose,
)
from fsm_localisation_test_support import build_scan, Harness
import launch
from launch.substitutions import PathJoinSubstitution
import launch_ros.actions
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import pytest
import rclpy

ODOMETRY_NODE = 'fsm_localisation'
AMELIORATION_NODE = 'fsm_localisation_amelioration'

FIRST_SECOND = 1700000000
SCAN_PERIOD_NS = 100000000
CORRECTIONS = 3


def shipped_node(name, file_name):
    """Return a node that runs with one of the shipped parameter files."""
    return launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name=name,
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('fsm_localisation'), 'config', file_name])],
    )


@pytest.mark.launch_test
def generate_test_description():
    odometry = shipped_node(ODOMETRY_NODE, 'params_odometry.yaml')
    amelioration = shipped_node(AMELIORATION_NODE, 'params_amelioration.yaml')
    return (
        launch.LaunchDescription(
            [odometry, amelioration, launch_testing.actions.ReadyToTest()]),
        {'odometry': odometry, 'amelioration': amelioration},
    )


class TestBothModes(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.odometry = Harness()
        cls.amelioration = AmeliorationHarness(AMELIORATION_NODE)
        cls.odometry.wait_for_connection()
        cls.amelioration.wait_for_connection()

        cls.amelioration.publish_sensor_placement()
        cls.amelioration.publish_map((FIRST_SECOND, 0))
        cls.amelioration.spin(1.0)
        cls.odometry.call('start')
        cls.amelioration.call('start')

    @classmethod
    def tearDownClass(cls):
        cls.odometry.destroy_node()
        cls.amelioration.destroy_node()
        rclpy.shutdown()

    def test_corrections_are_made_after_the_odometry_has_published(self):
        """
        Correct every estimate that comes after a step of the odometry.

        The laser stands still and both nodes read the same scans.
        """
        self.odometry.publish(
            build_scan((FIRST_SECOND, 0), true_sensor_pose()))
        self.odometry.spin()

        for index in range(1, CORRECTIONS + 1):
            stamp = (FIRST_SECOND, index * SCAN_PERIOD_NS)
            self.assertIsNotNone(
                self.odometry.step_after(
                    build_scan(stamp, true_sensor_pose())),
                'the scan led to no odometry')
            self.amelioration.spin(0.5)

            self.amelioration.publish_estimate(stamp,
                                               displaced((0.10, -0.08, 0.0)))
            self.amelioration.spin(2.0)
            self.assertEqual(len(self.amelioration.corrected), index,
                             'the estimate after step %d of the odometry was '
                             'not corrected' % index)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_both_nodes_exited_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
