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
A wheel start whose wheel odometry jumps.

With start_from_wheel_odometry on, each match starts where the wheel odometry's
motion since the last matched scan puts the scan. When the wheel odometry
begins anew elsewhere, that motion leads out of the room. The scan has to be
matched without the wheels then, and the scans after it from the wheels again.

The transform tree holds the laser in the wheel odometry frame at each scan's
stamp.
"""

import unittest

from fsm_amelioration_test_support import compose, SENSOR_FRAME, wrap, yaw_of
from fsm_localisation_test_support import (
    build_scan,
    Harness,
    planar_transform,
)
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from tf2_msgs.msg import TFMessage

ODOM_FRAME = 'odom'
FIRST_SECOND = 1700000000

START = (3.0, 2.5, 0.0)
SMALL_STEP = (0.05, 0.0, 0.0)
LARGE_STEP = (1.2, 0.8, 0.6)
WHEEL_JUMP = 20.0

POSITION_TOLERANCE = 0.01
HEADING_TOLERANCE = 0.01


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name='fsm_localisation',
        output='screen',
        parameters=[{'mode': 'odometry',
                     'start_from_wheel_odometry': True,
                     'odom_frame_id': ODOM_FRAME}],
    )
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {'fsm_localisation': node},
    )


class TestWheelStart(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.harness = Harness()
        cls.transform_publisher = cls.harness.create_publisher(
            TFMessage, '/tf', 10)
        cls.harness.wait_for_connection()
        cls.harness.call('start')

    @classmethod
    def tearDownClass(cls):
        cls.harness.destroy_node()
        rclpy.shutdown()

    def send(self, index, pose, wheel_error=0.0):
        """
        Send the laser's transform, then its scan, and return the odometry.

        The wheels put the laser further along x by their error.
        """
        stamp = (FIRST_SECOND, index * 100000000)
        wheel_pose = (pose[0] + wheel_error, *pose[1:])
        self.transform_publisher.publish(TFMessage(transforms=[
            planar_transform(stamp, ODOM_FRAME, SENSOR_FRAME, wheel_pose)]))
        self.harness.spin(0.5)
        return self.harness.step_after(build_scan(stamp, pose), timeout=3.0)

    def assert_step(self, message, step):
        """Require odometry with this displacement."""
        self.assertIsNotNone(message, 'the scan led to no odometry')
        found = message.pose.pose
        self.assertAlmostEqual(found.position.x, step[0],
                               delta=POSITION_TOLERANCE)
        self.assertAlmostEqual(found.position.y, step[1],
                               delta=POSITION_TOLERANCE)
        self.assertAlmostEqual(wrap(yaw_of(found.orientation) - step[2]), 0.0,
                               delta=HEADING_TOLERANCE)

    def test_the_odometry_goes_on_when_the_wheels_begin_anew_elsewhere(
            self, proc_output, fsm_localisation):
        """
        Match the scan at the jump without the wheels, and warn.

        The large step after the jump shows that the wheels are used again.
        Without them its match settles on a pose turned by half a turn, which
        was measured, because the room looks the same from there.
        """
        near = compose(START, SMALL_STEP)
        self.send(0, START)

        self.assert_step(self.send(1, near, WHEEL_JUMP), SMALL_STEP)
        proc_output.assertWaitFor('without the wheel odometry',
                                  process=fsm_localisation, timeout=10,
                                  stream='stderr')

        self.assert_step(
            self.send(2, compose(near, LARGE_STEP), WHEEL_JUMP), LARGE_STEP)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
