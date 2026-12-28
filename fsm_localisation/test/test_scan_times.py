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
What the odometry makes of the times its scans are stamped with.

The node runs with every setting that uses those times: the start from the
previous motion and both motion limits. The laser moves 2 cm in the 0.1 s from
one scan to the next, well below the limits. A recording that is played in a
loop makes the stamps jump back, and a node that is stopped for a while sees
them jump ahead. Neither may keep the scans that come after from a pose.

The cases share one node and one drive, so they are numbered and run in order.
"""

import unittest

from fsm_localisation_test_support import build_scan, Harness
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy

MAX_SPEED = 1.0
MAX_TURN_RATE = 1.0

FIRST_SECOND = 1700000000
NANOSECONDS = 1000000000
SCAN_PERIOD = 0.1
STEP = 0.02
JUMP_BACK = -100
PAUSE = 1000

FAST_STEP = 0.15
SLOW_STEP = 0.18

TOLERANCE = 0.005


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name='fsm_localisation',
        output='screen',
        parameters=[{'mode': 'odometry',
                     'start_from_previous_motion': True,
                     'max_speed': MAX_SPEED,
                     'max_turn_rate': MAX_TURN_RATE}],
    )
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {'fsm_localisation': node},
    )


class TestScanTimes(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.harness = Harness()
        cls.harness.wait_for_connection()
        cls.harness.call('start')
        cls.x = 1.0
        cls.time_ns = FIRST_SECOND * NANOSECONDS

        cls.harness.publish(cls.next_scan())
        cls.harness.spin()

    @classmethod
    def tearDownClass(cls):
        cls.harness.destroy_node()
        rclpy.shutdown()

    @classmethod
    def next_scan(cls, step=STEP, seconds_ahead=0):
        """Return the scan one step on, one period and some seconds later."""
        cls.x += step
        cls.time_ns += round((SCAN_PERIOD + seconds_ahead) * NANOSECONDS)
        return build_scan(divmod(cls.time_ns, NANOSECONDS), (cls.x, 2.5, 0.0))

    def assert_step(self, message, step, seconds):
        """Require this displacement, and the velocity it has over a time."""
        self.assertIsNotNone(message, 'the scan led to no odometry')
        self.assertAlmostEqual(message.pose.pose.position.x, step,
                               delta=TOLERANCE)
        self.assertAlmostEqual(message.twist.twist.linear.x, step / seconds,
                               delta=TOLERANCE / seconds)

    def test_1_stamps_that_jump_back_do_not_stop_the_odometry(self):
        """
        Match every scan after the stamps have jumped back by 100 s.

        The scan at the jump has no velocity, because no time is known for its
        step.
        """
        for _ in range(2):
            self.assert_step(self.harness.step_after(self.next_scan()),
                             STEP, SCAN_PERIOD)

        message = self.harness.step_after(
            self.next_scan(seconds_ahead=JUMP_BACK), timeout=5.0)
        self.assertIsNotNone(message, 'the scan at the jump led to nothing')
        self.assertAlmostEqual(message.pose.pose.position.x, STEP,
                               delta=TOLERANCE)
        self.assertEqual(message.twist.twist.linear.x, 0.0)

        for _ in range(2):
            self.assert_step(self.harness.step_after(self.next_scan()),
                             STEP, SCAN_PERIOD)

    def test_2_the_velocity_after_a_refused_scan_spans_both_periods(self):
        """
        Divide the step after a refused scan by the time since the last match.

        The first scan moves at 1.5 m/s and is refused. The next one lies
        3 cm further on, so it moves at 0.9 m/s over the two periods.
        """
        self.assertIsNone(self.harness.step_after(
            self.next_scan(step=FAST_STEP), timeout=1.5))

        message = self.harness.step_after(
            self.next_scan(step=SLOW_STEP - FAST_STEP))
        self.assert_step(message, SLOW_STEP, 2.0 * SCAN_PERIOD)

    def test_3_a_start_after_a_stop_does_not_continue_the_motion(self):
        """
        Match the first scan after the node was stopped for 1000 s.

        A node that went on with the motion from before the stop would start
        that match far outside the room.
        """
        self.harness.call('stop')
        self.harness.call('start')

        message = self.harness.step_after(
            self.next_scan(seconds_ahead=PAUSE), timeout=5.0)
        self.assertIsNotNone(message, 'no odometry came after the start')
        self.assertAlmostEqual(message.pose.pose.position.x, STEP,
                               delta=TOLERANCE)

    def test_4_a_gap_without_a_stop_costs_one_scan(self):
        """
        Refuse the scan after a gap of 1000 s, and match the next one.

        The first scan sets the motion that is continued over the gap.
        """
        self.assertIsNotNone(self.harness.step_after(self.next_scan()))

        self.assertIsNone(self.harness.step_after(
            self.next_scan(seconds_ahead=PAUSE), timeout=1.5))

        message = self.harness.step_after(self.next_scan(), timeout=5.0)
        self.assertIsNotNone(message, 'no odometry came after the gap')
        self.assertAlmostEqual(message.pose.pose.position.x, 2.0 * STEP,
                               delta=TOLERANCE)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
