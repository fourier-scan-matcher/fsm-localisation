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
A stop that arrives while the trajectory is being cleared.

The service that clears the trajectory waits until the match that runs has
published its result. Services are answered on other threads meanwhile, so a
stop can arrive during that wait, and it has to hold.

The scans carry many rays, so that one match takes long enough for both calls
to arrive while it runs.
"""

import unittest

from fsm_localisation_test_support import (
    build_scan,
    FIRST_STAMP,
    Harness,
    SECOND_STAMP,
    THIRD_STAMP,
)
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from std_srvs.srv import Trigger

MANY_RAYS = 14400
CALL_SPACING = 0.05


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name='fsm_localisation',
        output='screen',
        parameters=[{'mode': 'odometry'}],
    )
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {'fsm_localisation': node},
    )


class TestClearAndStop(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.harness = Harness()
        cls.harness.wait_for_connection()
        cls.harness.call('start')

    @classmethod
    def tearDownClass(cls):
        cls.harness.destroy_node()
        rclpy.shutdown()

    def ask(self, name):
        """Call a service and return the answer that is to come."""
        answer = self.harness.service_clients[name].call_async(
            Trigger.Request())
        self.harness.spin(CALL_SPACING)
        return answer

    def test_a_stop_during_a_clear_holds(self):
        """
        Match no scan after a stop that arrived while a clear was waiting.

        The clear is called while the second scan is matched, and the stop
        while the clear waits for that match.
        """
        first, second, third = (
            build_scan(stamp, (3.0 + 0.02 * index, 2.5, 0.0), size=MANY_RAYS)
            for index, stamp in enumerate(
                (FIRST_STAMP, SECOND_STAMP, THIRD_STAMP)))

        self.harness.publish(first)
        self.harness.spin()
        self.harness.publish(second)
        self.harness.spin(CALL_SPACING)
        answers = [self.ask('clear_estimated_trajectory'), self.ask('stop')]
        for answer in answers:
            rclpy.spin_until_future_complete(self.harness, answer,
                                             timeout_sec=20.0)
            self.assertTrue(answer.done())
            self.assertTrue(answer.result().success)
        self.harness.spin()
        self.assertEqual(len(self.harness.odometry), 1,
                         'the second scan led to no odometry')

        self.harness.clear()
        self.harness.publish(third)
        self.harness.spin(3.0)
        self.assertEqual(self.harness.odometry, [],
                         'the stopped node matched a scan')


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
