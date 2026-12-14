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
A wheel start whose transform tree holds no route to the laser.

With start_from_wheel_odometry on, the node places the laser in the wheel
odometry frame at each scan's stamp, and waits up to tf_lookup_timeout for the
transform tree to allow it. A tree that holds no route at all from that frame
to the laser, because a frame is missing or misspelt, will not allow it however
long the node waits. Recordings without the laser's mounting are such a tree.
Waiting the whole timeout on every scan there cost each scan a tenth of a
second, so the node dropped scans it could have matched.

**The node does not wait without a route.** While the tree holds no route
at the newest time it knows, the node looks up without waiting. The first
case sends scans into a tree that holds no frame at all and times how long
each takes to come back as odometry. The second sends them into a tree where
the wheel odometry frame hangs below a map frame and the laser is in another
tree, as on the truck for the first second of a recording. There a lookup
fails on time as well as on the route, and waiting cannot help.

**A route that appears later is used.** The third case puts the laser into
the tree after those scans. The first scan after that finds the route without
waiting, and the node waits again from the scan after it, for a transform that
comes later than its scan.
"""

import time
import unittest

from fsm_localisation_test_support import build_scan, Harness
from geometry_msgs.msg import TransformStamped
import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from tf2_msgs.msg import TFMessage

TIMEOUT = 1.0
ANSWER_BOUND = 0.5 * TIMEOUT
LATE_TRANSFORM = 0.3
ODOM_FRAME = 'odom'
MAP_FRAME = 'map'
LASER_FRAME = 'base_laser_link'
POSE = (3.0, 2.5, 0.0)
FIRST_SECOND = 1700000000
SCAN_PERIOD_NS = 100000000


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name='fsm_localisation',
        output='screen',
        parameters=[{'mode': 'odometry',
                     'start_from_wheel_odometry': True,
                     'odom_frame_id': ODOM_FRAME,
                     'tf_lookup_timeout': TIMEOUT}],
    )
    return (
        launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {'fsm_localisation': node},
    )


def stamp_of(index):
    """Return the stamp of the scan with this index, ten scans a second."""
    nanoseconds = index * SCAN_PERIOD_NS
    return (FIRST_SECOND + nanoseconds // 1000000000,
            nanoseconds % 1000000000)


def identity(stamp, parent, child):
    """Return a transform from parent to child that moves nothing."""
    message = TransformStamped()
    message.header.stamp.sec, message.header.stamp.nanosec = stamp
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.rotation.w = 1.0
    return TFMessage(transforms=[message])


def laser_in_odom(stamp):
    """Return the laser at the odometry frame's origin, at a stamp."""
    return identity(stamp, ODOM_FRAME, LASER_FRAME)


class TestWheelStartWithoutRoute(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.harness = Harness()
        cls.transform_publisher = cls.harness.create_publisher(
            TFMessage, '/tf', 10)
        cls.harness.wait_for_connection()
        cls.harness.call('start')
        cls.next_index = 0

        cls.harness.publish(build_scan(cls.take_stamp(), POSE))
        cls.harness.spin(TIMEOUT + 0.5)
        cls.map_stamp = cls.take_stamp()

    @classmethod
    def tearDownClass(cls):
        cls.harness.destroy_node()
        rclpy.shutdown()

    @classmethod
    def take_stamp(cls):
        stamp = stamp_of(cls.next_index)
        cls.next_index += 1
        return stamp

    def answer_time(self, stamp, transform_after=None):
        """
        Send one scan and return how long its odometry took to come back.

        With transform_after, the laser's transform at the scan's stamp goes
        out that many seconds after the scan.
        """
        answered = len(self.harness.odometry)
        sent = time.monotonic()
        self.harness.publish(build_scan(stamp, POSE))

        if transform_after is not None:
            self.harness.spin(transform_after)
            self.transform_publisher.publish(laser_in_odom(stamp))

        deadline = sent + 3.0 * TIMEOUT
        while (len(self.harness.odometry) == answered
               and time.monotonic() < deadline):
            rclpy.spin_once(self.harness, timeout_sec=0.01)

        self.assertGreater(len(self.harness.odometry), answered,
                           'the scan stamped %d.%09d never came back as '
                           'odometry' % stamp)
        return time.monotonic() - sent

    def assert_answered_without_waiting(self, tree):
        """Require three scans to come back within half the timeout."""
        times = [self.answer_time(self.take_stamp()) for _ in range(3)]

        self.assertLess(max(times), ANSWER_BOUND,
                        'with %s, three scans took %s s to come back. The '
                        'bound is %.2f s, half the lookup timeout of %.2f s'
                        % (tree, ', '.join('%.3f' % t for t in times),
                           ANSWER_BOUND, TIMEOUT))

    def test_1_without_a_route_the_node_does_not_wait(self):
        """
        Answer each scan well within the lookup timeout, with no frames.

        The first scan was sent when the case set up. The bound is half the
        timeout, which a scan that waits the whole timeout cannot meet.
        """
        self.assert_answered_without_waiting('no frame in the tree')

    def test_2_with_odom_in_another_tree_the_node_does_not_wait(self):
        """
        Answer each scan well within the lookup timeout, odom under map.

        The map frame's one transform to odom is older than every scan after
        it, so each lookup fails on time before it fails on the route, and a
        node that waits whenever the failure is on time waits every scan.
        """
        self.transform_publisher.publish(
            identity(self.map_stamp, MAP_FRAME, ODOM_FRAME))
        self.harness.spin(0.2)

        self.assert_answered_without_waiting(
            'odom below map and the laser in another tree')

    def test_3_a_route_that_appears_later_is_waited_for_again(self):
        """
        Wait for a late transform once the tree has held a route.

        The laser's transform for the first scan goes out before that scan,
        so the node finds it without waiting. The transform for the second
        scan goes out after the second scan, and the node has to wait for it.
        A node that never waits again answers the second scan before its
        transform goes out.
        """
        stamp = self.take_stamp()
        self.transform_publisher.publish(laser_in_odom(stamp))
        self.harness.spin(0.2)
        self.answer_time(stamp)

        waited = self.answer_time(self.take_stamp(),
                                  transform_after=LATE_TRANSFORM)

        self.assertGreaterEqual(
            waited, LATE_TRANSFORM,
            'once the tree held a route, the scan whose transform went out '
            '%.2f s after it came back after %.3f s, so the node did not wait '
            'for that transform' % (LATE_TRANSFORM, waited))
        self.assertLess(
            waited, TIMEOUT,
            'once the tree held a route, the scan whose transform went out '
            '%.2f s after it came back after %.3f s, the whole lookup timeout '
            'of %.2f s' % (LATE_TRANSFORM, waited, TIMEOUT))
