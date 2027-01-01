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
Where the correcting mode takes the covariance of the corrected pose from.

covariance_source chooses between the node's own estimate, the default, and
a copy of the incoming estimate's covariance, which
test_amelioration_behaviour covers. This file launches one node that leaves
covariance_source at its default.
Two more nodes take the estimate with the same seed, one with its sensor at
the robot's origin and one with its sensor mounted off it, so that the
covariance on the base can be checked against the covariance of the sensor.
"""

import math
import time
import unittest

from fsm_amelioration_test_support import (
    AmeliorationHarness,
    build_estimate,
    compose,
    displaced,
    NODE_NAME,
    relative,
    ROBOT_FRAME,
    SENSOR_FRAME,
    SENSOR_ON_ROBOT,
    wrap,
    yaw_of,
)
from fsm_covariance_test_support import (
    blocks_agree,
    outside_planar_block,
    parameter_values,
    planar_block,
    ROUNDING_TOLERANCE,
    sandwiched,
    size_of,
    subtracted,
    transposed,
)
from fsm_localisation_test_support import SERVICE_TIMEOUT
from geometry_msgs.msg import PoseWithCovarianceStamped
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from rcl_interfaces.msg import ParameterType
import rclpy
from std_srvs.srv import Trigger

FIRST = (1700000000, 0)
SECOND = (1700000000, 200000000)

DISPLACEMENT = (0.10, -0.08, 0.0)

CENTRED_NODE = 'fsm_localisation_centred'
MOUNTED_NODE = 'fsm_localisation_mounted'
CENTRED_ESTIMATE_TOPIC = '/centred_estimate'
MOUNTED_ESTIMATE_TOPIC = '/mounted_estimate'
SCAN_TOPIC = '/base_scan'
MATCH_SEED = 7
ORIGIN = (0.0, 0.0, 0.0)

SENSOR_POSE_ROUNDING = 1e-9

QUEUE_DEPTH = 10
CONNECTION_TIMEOUT = 20.0
CONNECTION_POLL = 0.05
SCAN_SETTLE = 0.5
CORRECTION_SETTLE = 3.0


def seeded_estimate_node(name, robot_frame_id, estimate_topic):
    """Return a node that estimates its covariance from a seeded match."""
    return launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name=name,
        output='screen',
        parameters=[{'mode': 'amelioration',
                     'covariance_source': 'estimate',
                     'rng_seed': MATCH_SEED,
                     'robot_frame_id': robot_frame_id,
                     'pose_estimate_input_topic': estimate_topic}],
    )


def wait_for_subscribers(harness, topic, node_names):
    """Block until every named node has subscribed to topic."""
    deadline = time.monotonic() + CONNECTION_TIMEOUT
    while not set(node_names) <= {
            info.node_name
            for info in harness.get_subscriptions_info_by_topic(topic)}:
        assert time.monotonic() < deadline, \
            'not every one of %r subscribed to %s' % (node_names, topic)
        rclpy.spin_once(harness, timeout_sec=CONNECTION_POLL)


def start(harness, node_name):
    """Call the start service of the named node and return its response."""
    client = harness.create_client(Trigger, '/%s/start' % node_name)
    assert client.wait_for_service(timeout_sec=SERVICE_TIMEOUT), \
        'the start service of %s never appeared' % node_name
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(harness, future,
                                     timeout_sec=SERVICE_TIMEOUT)
    assert future.result() is not None, \
        'the start service of %s did not respond' % node_name
    return future.result()


def pose_of(message):
    """Return the x, y and heading of a published pose estimate."""
    pose = message.pose.pose
    return (pose.position.x, pose.position.y, yaw_of(pose.orientation))


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='fsm_localisation',
        executable='fsm_localisation_interface_node',
        name=NODE_NAME,
        output='screen',
        parameters=[{'mode': 'amelioration'}],
    )
    centred = seeded_estimate_node(CENTRED_NODE, SENSOR_FRAME,
                                   CENTRED_ESTIMATE_TOPIC)
    mounted = seeded_estimate_node(MOUNTED_NODE, ROBOT_FRAME,
                                   MOUNTED_ESTIMATE_TOPIC)
    return (
        launch.LaunchDescription(
            [node, centred, mounted, launch_testing.actions.ReadyToTest()]),
        {'fsm_localisation': node},
    )


class TestCovarianceSource(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.harness = AmeliorationHarness()
        self.harness.wait_for_connection()
        self.harness.publish_sensor_placement()
        self.harness.publish_map(FIRST)
        self.harness.spin(1.0)

    def tearDown(self):
        self.harness.call('stop')
        self.harness.destroy_node()

    def test_the_covariance_source_defaults_to_the_estimate(self):
        """Declare covariance_source with the node's own estimate as default."""
        values = parameter_values(self.harness, NODE_NAME,
                                  ('covariance_source',), SERVICE_TIMEOUT)

        self.assertEqual(len(values), 1)
        self.assertEqual(values[0].type, ParameterType.PARAMETER_STRING)
        self.assertEqual(values[0].string_value, 'estimate')

    def test_the_estimate_source_publishes_the_nodes_own_covariance(self):
        """
        Publish the node's own x, y and yaw covariance, not the input's.

        The input's covariance is the one build_estimate attaches.
        """
        self.harness.call('start')
        self.harness.clear()
        self.harness.publish_scan(FIRST)
        self.harness.spin(0.5)
        self.harness.publish_estimate(SECOND, displaced(DISPLACEMENT))
        self.harness.spin(3.0)

        self.assertEqual(len(self.harness.corrected), 1)
        covariance = self.harness.corrected[0].pose.covariance
        block = planar_block(covariance)
        incoming = planar_block(
            build_estimate(SECOND, displaced(DISPLACEMENT)).pose.covariance)

        self.assertFalse(blocks_agree(block, incoming),
                         'the input covariance came through: %r' % block)
        for axis in range(len(block)):
            self.assertGreater(block[axis][axis], 0.0, 'axis %d' % axis)
        self.assertTrue(blocks_agree(block, transposed(block)),
                        'the block is not symmetric: %r' % block)
        self.assertEqual(outside_planar_block(covariance),
                         [0.0] * len(outside_planar_block(covariance)))

    def test_the_estimated_covariance_is_carried_from_sensor_to_base(self):
        """
        Publish J C J^T on the base, C being the covariance of the sensor pose.

        C is what the node whose robot frame is the sensor's frame publishes,
        and J is the Jacobian of compose(A, B) with respect to A, written out
        at A the corrected sensor pose and B the inverse of the mounting.
        """
        corrected = {CENTRED_NODE: [], MOUNTED_NODE: []}
        for name, collected in corrected.items():
            self.harness.create_subscription(
                PoseWithCovarianceStamped, '/%s/pose_estimate' % name,
                collected.append, QUEUE_DEPTH)
        estimate_publishers = {
            topic: self.harness.create_publisher(
                PoseWithCovarianceStamped, topic, QUEUE_DEPTH)
            for topic in (CENTRED_ESTIMATE_TOPIC, MOUNTED_ESTIMATE_TOPIC)}

        wait_for_subscribers(self.harness, SCAN_TOPIC, list(corrected))
        wait_for_subscribers(self.harness, CENTRED_ESTIMATE_TOPIC,
                             [CENTRED_NODE])
        wait_for_subscribers(self.harness, MOUNTED_ESTIMATE_TOPIC,
                             [MOUNTED_NODE])
        for name in corrected:
            self.assertTrue(start(self.harness, name).success, name)

        base_estimate = displaced(DISPLACEMENT)
        sensor_estimate = compose(base_estimate, SENSOR_ON_ROBOT)
        self.harness.publish_scan(FIRST)
        self.harness.spin(SCAN_SETTLE)
        estimate_publishers[CENTRED_ESTIMATE_TOPIC].publish(
            build_estimate(SECOND, sensor_estimate))
        estimate_publishers[MOUNTED_ESTIMATE_TOPIC].publish(
            build_estimate(SECOND, base_estimate))
        self.harness.spin(CORRECTION_SETTLE)

        for name, collected in corrected.items():
            self.assertEqual(len(collected), 1, name)
        centred = corrected[CENTRED_NODE][0]
        mounted = corrected[MOUNTED_NODE][0]

        sensor = pose_of(centred)
        mounted_sensor = compose(pose_of(mounted), SENSOR_ON_ROBOT)
        pose_gap = max(abs(sensor[0] - mounted_sensor[0]),
                       abs(sensor[1] - mounted_sensor[1]),
                       abs(wrap(sensor[2] - mounted_sensor[2])))
        self.assertLessEqual(
            pose_gap, SENSOR_POSE_ROUNDING,
            'the two corrected sensor poses differ: %r and %r'
            % (sensor, mounted_sensor))

        inverse_mounting = relative(SENSOR_ON_ROBOT, ORIGIN)
        x_b, y_b = inverse_mounting[0], inverse_mounting[1]
        t_a = sensor[2]
        jacobian = [
            [1.0, 0.0, -math.sin(t_a) * x_b - math.cos(t_a) * y_b],
            [0.0, 1.0, math.cos(t_a) * x_b - math.sin(t_a) * y_b],
            [0.0, 0.0, 1.0]]
        expected = sandwiched(jacobian, planar_block(centred.pose.covariance))
        published = planar_block(mounted.pose.covariance)

        gap = max(abs(value)
                  for row in subtracted(published, expected) for value in row)
        scale = max(size_of(published), size_of(expected))
        self.assertTrue(
            blocks_agree(published, expected),
            'largest difference %.3e, %.3e of the block size, against a '
            'rounding tolerance of %.0e of it; the sensor poses differ by '
            '%.3e; published %r, expected %r'
            % (gap, gap / scale, ROUNDING_TOLERANCE, pose_gap, published,
               expected))


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info, fsm_localisation):
        launch_testing.asserts.assertExitCodes(proc_info,
                                               process=fsm_localisation)
