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
A wheel start on a robot whose tree places the laser.

The node runs with the shipped parameter file and start_from_wheel_odometry
on. The tree is the usual one: the wheel odometry places the robot in odom, and
the robot's own tree places the laser on the robot. The node finds the laser in
odom through both. If the transform it publishes placed the laser as well, the
laser would lose its place on the robot at the first step, and no later match
could start from the wheels.
"""

import unittest

from fsm_amelioration_test_support import (
    compose,
    placement_transform,
    relative,
    ROBOT_FRAME,
    SENSOR_ON_ROBOT,
    wrap,
    yaw_of,
)
from fsm_localisation_test_support import (
    build_scan,
    Harness,
    planar_transform,
)
import launch
from launch.substitutions import PathJoinSubstitution
import launch_ros.actions
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

ODOM_FRAME = 'odom'
FIRST_SECOND = 1700000000
SCAN_PERIOD_NS = 100000000

ROBOT_POSES = ((2.0, 1.2, 0.0), (3.1, 1.9, 0.6), (3.6, 3.2, 1.2))

POSITION_TOLERANCE = 0.01
HEADING_TOLERANCE = 0.01


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name='fsm_localisation',
        output='screen',
        parameters=[
            PathJoinSubstitution([FindPackageShare('fsm_localisation'),
                                  'config', 'params_odometry.yaml']),
            {'start_from_wheel_odometry': True}],
    )
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {'fsm_localisation': node},
    )


class TestWheelStartOnRobot(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.harness = Harness()
        cls.transform_publisher = cls.harness.create_publisher(
            TFMessage, '/tf', 10)

        latched = QoSProfile(depth=1)
        latched.reliability = ReliabilityPolicy.RELIABLE
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        cls.static_transform_publisher = cls.harness.create_publisher(
            TFMessage, '/tf_static', latched)
        cls.static_transform_publisher.publish(
            TFMessage(transforms=[placement_transform(SENSOR_ON_ROBOT)]))

        cls.harness.wait_for_connection()
        cls.harness.call('start')

    @classmethod
    def tearDownClass(cls):
        cls.harness.destroy_node()
        rclpy.shutdown()

    def send(self, index):
        """Send the robot's transform, then the scan, at one of its poses."""
        stamp = (FIRST_SECOND, index * SCAN_PERIOD_NS)
        robot = ROBOT_POSES[index]
        self.transform_publisher.publish(TFMessage(transforms=[
            planar_transform(stamp, ODOM_FRAME, ROBOT_FRAME, robot)]))
        self.harness.spin(0.5)
        return self.harness.step_after(
            build_scan(stamp, compose(robot, SENSOR_ON_ROBOT)), timeout=3.0)

    def test_every_step_starts_from_the_wheels(self):
        """
        Measure both steps of a drive, the second of which needs the wheels.

        Without the wheels the match of the second step settles on a pose
        turned by half a turn, which was measured, because the room looks the
        same from there.
        """
        self.send(0)

        for index in range(1, len(ROBOT_POSES)):
            before, after = (compose(robot, SENSOR_ON_ROBOT)
                             for robot in ROBOT_POSES[index - 1:index + 1])
            step = relative(before, after)

            message = self.send(index)
            self.assertIsNotNone(message, 'step %d gave no odometry' % index)
            found = message.pose.pose
            self.assertAlmostEqual(found.position.x, step[0],
                                   delta=POSITION_TOLERANCE,
                                   msg='step %d' % index)
            self.assertAlmostEqual(found.position.y, step[1],
                                   delta=POSITION_TOLERANCE,
                                   msg='step %d' % index)
            self.assertAlmostEqual(
                wrap(yaw_of(found.orientation) - step[2]), 0.0,
                delta=HEADING_TOLERANCE, msg='step %d' % index)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
