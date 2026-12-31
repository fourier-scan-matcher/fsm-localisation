# Copyright 2022 Alexandros Filotheou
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
Behaviour of the running node, independent of whether its numbers are right.

Whether the matcher computes the right answer is settled elsewhere, against the
reference build. What is checked here is the surface the node presents: that
the services do what they say, that frames and stamps come out as documented,
and that malformed input is refused rather than crashing.

Every case shares one node, so each begins by putting it into a known state.
The properties that only a never started node can show live in the startup
test, which gets a node of its own.
"""

import math
import time
import unittest

from fsm_covariance_test_support import (
    blocks_agree,
    carried_from_base,
    determinant,
    interval_between,
    negative_minors,
    outside_planar_block,
    parameter_values,
    planar_block,
    ROUNDING_TOLERANCE,
    size_of,
    stamp_of,
    subtracted,
    transposed,
)
from fsm_localisation_test_support import (
    BEFORE_ZERO_STAMP,
    build_scan,
    FIRST_STAMP,
    FOURTH_STAMP,
    Harness,
    SECOND_STAMP,
    SERVICE_TIMEOUT,
    THIRD_STAMP,
    with_sector_reading,
)
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.qos import ReliabilityPolicy

FITTED_COVARIANCE_SCALES = {
    'map_covariance_scale': 3500.0,
    'odometry_covariance_scale': 440.0,
}

RANGE_MIN = 0.023
BELOW_RANGE_MIN = 0.001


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


class TestNodeBehaviour(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.harness = Harness()
        self.harness.wait_for_connection()
        self.harness.spin(0.5)

        self.harness.call('stop')
        self.harness.call('clear_estimated_trajectory')
        self.harness.clear()

    def tearDown(self):
        self.harness.destroy_node()

    def drive(self, poses, stamps):
        for stamp, pose in zip(stamps, poses):
            self.harness.publish(build_scan(stamp, pose))
            self.harness.spin()

    def test_a_stopped_node_ignores_scans(self):
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        self.assertEqual(self.harness.odometry, [])
        self.assertEqual(self.harness.poses, [])

    def test_starting_resumes_output_and_stopping_halts_it_again(self):
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])
        self.assertGreater(len(self.harness.odometry), 0)

        response = self.harness.call('stop')
        self.assertTrue(response.success)
        self.assertTrue(response.message)

        self.harness.clear()
        self.harness.publish(build_scan(THIRD_STAMP, (3.04, 2.5, 0.0)))
        self.harness.spin()
        self.assertEqual(self.harness.odometry, [])

        self.assertTrue(self.harness.call('start').success,
                        'the node did not survive being stopped')

    def test_a_scan_stamped_before_zero_is_ignored_and_the_next_matched(self):
        """
        Ignore a scan stamped before zero and match the scan after it.

        A ROS time holds no time before zero, and building one throws. A throw
        that escaped the callback would stop the node, so the case sends a
        scan after that one as well and requires the odometry it produces.
        """
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.01, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, BEFORE_ZERO_STAMP, SECOND_STAMP])

        stamps = [(message.header.stamp.sec, message.header.stamp.nanosec)
                  for message in self.harness.odometry]

        self.assertTrue(set(stamps) <= {FIRST_STAMP, SECOND_STAMP},
                        'odometry was published stamped %s, where only the two '
                        'scans stamped at or after zero may produce any'
                        % sorted(set(stamps) - {FIRST_STAMP, SECOND_STAMP}))
        self.assertIn(SECOND_STAMP, stamps,
                      'no odometry came from the scan after the one stamped '
                      'before zero')

    def test_clear_estimated_trajectory_empties_the_path(self):
        self.harness.call('start')
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0), (3.04, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP, THIRD_STAMP])
        self.assertGreater(len(self.harness.paths[-1].poses), 1)

        response = self.harness.call('clear_estimated_trajectory')
        self.assertTrue(response.success)
        self.assertTrue(response.message)

        self.harness.clear()
        self.harness.publish(build_scan(FOURTH_STAMP, (3.06, 2.5, 0.0)))
        self.harness.spin()

        self.assertEqual(len(self.harness.paths[-1].poses), 1,
                         'the path was not emptied')

    def test_output_is_stamped_from_the_scan_that_produced_it(self):
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        self.assertGreater(len(self.harness.odometry), 0)

        stamp = self.harness.odometry[-1].header.stamp
        self.assertEqual((stamp.sec, stamp.nanosec), SECOND_STAMP)

        stamp = self.harness.poses[-1].header.stamp
        self.assertEqual((stamp.sec, stamp.nanosec), SECOND_STAMP)

    def test_frames_are_as_configured_and_carry_no_leading_slash(self):
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        odometry = self.harness.odometry[-1]
        self.assertEqual(odometry.header.frame_id, 'lo')
        self.assertEqual(odometry.child_frame_id, 'base_laser_link')
        self.assertEqual(self.harness.poses[-1].header.frame_id, 'map')

        transform = self.harness.transforms[-1].transforms[0]
        self.assertEqual(transform.header.frame_id, 'lo')
        self.assertEqual(transform.child_frame_id, 'fsm_localisation/sensor')

        for name in (odometry.header.frame_id, odometry.child_frame_id,
                     self.harness.poses[-1].header.frame_id):
            self.assertFalse(name.startswith('/'), name)

    def test_the_odometry_names_the_frame_of_its_scan(self):
        """
        Name the scan's own frame in the odometry, and not in the transform.

        A robot's tree places the scan's frame, so a consumer can carry the
        velocity to the robot from there. The transform places a frame of the
        node's own.
        """
        self.harness.call('start')
        self.harness.clear()
        for stamp, x in ((FIRST_STAMP, 3.0), (SECOND_STAMP, 3.02)):
            scan = build_scan(stamp, (x, 2.5, 0.0))
            scan.header.frame_id = 'another_laser_link'
            self.harness.publish(scan)
            self.harness.spin()

        self.assertEqual(self.harness.odometry[-1].child_frame_id,
                         'another_laser_link')
        self.assertEqual(
            self.harness.transforms[-1].transforms[0].child_frame_id,
            'fsm_localisation/sensor')

    def test_a_scan_of_a_different_length_is_matched_rather_than_dropped(self):
        """
        The first scan settles the size and later scans are resampled to it.

        No size is configured by default, so the first scan's own resolution
        is what the session matches at. A driver that occasionally truncates a
        scan should cost one coarser match, not a gap in the odometry.
        """
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()
        self.harness.clear()

        self.harness.publish(build_scan(SECOND_STAMP, (3.02, 2.5, 0.0), size=180))
        self.harness.spin()
        self.assertEqual(len(self.harness.odometry), 1,
                         'a scan of a different length produced no output')

        self.harness.publish(build_scan(THIRD_STAMP, (3.04, 2.5, 0.0)))
        self.harness.spin()
        self.assertEqual(len(self.harness.odometry), 2,
                         'the node did not carry on afterwards')

    def test_parameters_take_their_documented_defaults(self):
        expected = {
            'scan_topic': '/base_scan',
            'global_frame_id': 'map',
            'base_frame_id': 'fsm_localisation/sensor',
            'lo_frame_id': 'lo',
            'size_scan': 0,
            'min_magnification_size': 0,
            'max_magnification_size': 3,
            'num_iterations': 2,
            'xy_bound': 0.2,
            'max_counter': 200,
            'max_recoveries': 10,
            'rng_seed': 0,
            'ray_search': 'angular',
            'keyframe_distance': 0.0,
            'keyframe_angle': 0.0,
            'start_from_previous_motion': False,
            'start_from_wheel_odometry': False,
            'max_speed': 0.0,
            'max_turn_rate': 0.0,
            'max_uncertainty_xy': 0.2,
            'max_uncertainty_t': math.pi / 4,
            'odom_frame_id': 'odom',
            'scan_qos_reliability': 'reliable',
            'scan_qos_depth': 1,
        }

        client = self.harness.create_client(
            GetParameters, '/fsm_localisation/get_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=SERVICE_TIMEOUT))

        request = GetParameters.Request()
        request.names = list(expected)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.harness, future,
                                         timeout_sec=SERVICE_TIMEOUT)

        values = future.result().values
        self.assertEqual(len(values), len(expected))

        for name, value in zip(expected, values):
            wanted = expected[name]
            if isinstance(wanted, bool):
                self.assertEqual(value.bool_value, wanted, name)
            elif isinstance(wanted, int):
                self.assertEqual(value.integer_value, wanted, name)
            elif isinstance(wanted, float):
                self.assertAlmostEqual(value.double_value, wanted, msg=name)
            else:
                self.assertEqual(value.string_value, wanted, name)

    def test_the_scan_subscription_is_reliable_by_default(self):
        deadline = time.monotonic() + 20.0
        subscription = None

        while subscription is None and time.monotonic() < deadline:
            found = self.harness.get_subscriptions_info_by_topic('/base_scan')
            if found:
                subscription = found[0]
            rclpy.spin_once(self.harness, timeout_sec=0.1)

        self.assertIsNotNone(subscription,
                             'the node does not appear among the subscribers')
        self.assertEqual(subscription.qos_profile.reliability,
                         ReliabilityPolicy.RELIABLE)

    def test_the_velocity_after_an_unusable_scan_spans_both_periods(self):
        """
        Count the time of the velocity from the last matched scan.

        The second scan has no valid range, so the displacement at the third
        one counts from the first, 0.2 s earlier. The velocity has to be that
        displacement over the same 0.2 s.
        """
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()

        unusable = build_scan(SECOND_STAMP, (3.02, 2.5, 0.0))
        unusable.ranges = [0.0] * len(unusable.ranges)
        self.harness.publish(unusable)
        self.harness.spin()
        self.harness.clear()

        self.harness.publish(build_scan(THIRD_STAMP, (3.04, 2.5, 0.0)))
        self.harness.spin()

        self.assertEqual(len(self.harness.odometry), 1)
        odometry = self.harness.odometry[0]
        displacement = odometry.pose.pose.position.x
        self.assertGreater(displacement, 0.0)
        self.assertAlmostEqual(odometry.twist.twist.linear.x,
                               displacement / 0.2)

    def test_readings_below_range_min_are_read_as_missing(self):
        """
        Publish the step that the same scans give with those readings missing.

        A sixth of the rays of every scan reads 0.001 m, below the range_min
        of 0.023 m that the scan carries. The step expected is the one that
        the node publishes when the same rays are not a number.
        """
        self.harness.call('start')

        steps = {}
        for reading, stamps in ((math.nan, (FIRST_STAMP, SECOND_STAMP)),
                                (BELOW_RANGE_MIN,
                                 (THIRD_STAMP, FOURTH_STAMP))):
            for stamp, x in zip(stamps, (3.0, 3.05)):
                scan = build_scan(stamp, (x, 2.5, 0.0))
                scan.range_min = RANGE_MIN
                scan.ranges = with_sector_reading(scan.ranges, reading)
                steps[reading] = self.harness.step_after(scan, timeout=2.0)

        missing = steps[math.nan].pose.pose
        below = steps[BELOW_RANGE_MIN].pose.pose
        self.assertAlmostEqual(below.position.x, missing.position.x)
        self.assertAlmostEqual(below.position.y, missing.position.y)
        self.assertAlmostEqual(below.orientation.z, missing.orientation.z)

    def test_two_scans_sharing_a_stamp_report_no_velocity(self):
        """
        A repeated stamp is ordinary input and must not yield an infinity.

        A replayed recording is free to carry the same stamp twice, and a
        driver that stamps on publication rather than on acquisition can emit
        two inside one clock tick. The displacement between the pair is still
        measured and is still published. The velocity is not, because there is
        no elapsed time to divide it by.
        """
        self.harness.call('start')
        self.harness.publish(build_scan(FIRST_STAMP, (3.0, 2.5, 0.0)))
        self.harness.spin()
        self.harness.clear()

        self.drive([(3.02, 2.5, 0.0), (3.04, 2.5, 0.0)],
                   [SECOND_STAMP, SECOND_STAMP])

        self.assertEqual(len(self.harness.odometry), 2,
                         'the two scans did not both produce odometry')

        moving = self.harness.odometry[0].twist.twist
        self.assertNotEqual(
            (moving.linear.x, moving.linear.y, moving.angular.z),
            (0.0, 0.0, 0.0),
            'the pair with time between them reported no velocity either, so '
            'this case would prove nothing about the pair without')

        odometry = self.harness.odometry[-1]
        twist = odometry.twist.twist

        for name, value in (('linear.x', twist.linear.x),
                            ('linear.y', twist.linear.y),
                            ('angular.z', twist.angular.z)):
            self.assertTrue(math.isfinite(value),
                            'twist %s came out as %r' % (name, value))
            self.assertEqual(value, 0.0, name)

        position = odometry.pose.pose.position
        self.assertTrue(math.isfinite(position.x),
                        'the measured displacement was dropped as well')
        self.assertTrue(math.isfinite(position.y),
                        'the measured displacement was dropped as well')

    def test_the_step_carries_a_covariance(self):
        """
        Publish a step covariance that is not all zeros after a match.

        A filter reads a covariance of zeros as a step known exactly.
        """
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        self.assertGreater(len(self.harness.odometry), 0)
        self.assertTrue(any(self.harness.odometry[-1].pose.covariance),
                        'the step was published with a covariance of zeros')

    def test_the_velocity_covariance_is_the_step_over_the_squared_interval(
            self):
        """
        Divide the step covariance by the squared time since the last match.

        The third scan has no valid range, so the fourth counts from the
        second. The intervals come from the header stamps the scans carry.
        The first scan is matched against the last scan of the case before,
        so only the second and the fourth are examined.
        """
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        unusable = build_scan(THIRD_STAMP, (3.04, 2.5, 0.0))
        unusable.ranges = [0.0] * len(unusable.ranges)
        self.harness.publish(unusable)
        self.harness.spin()

        self.harness.publish(build_scan(FOURTH_STAMP, (3.06, 2.5, 0.0)))
        self.harness.spin()

        examined = {stamp_of(odometry): odometry
                    for odometry in self.harness.odometry}

        for stamp, matched_before in ((SECOND_STAMP, FIRST_STAMP),
                                      (FOURTH_STAMP, SECOND_STAMP)):
            self.assertIn(stamp, examined, 'no step at %s' % (stamp,))
            odometry = examined[stamp]
            interval = interval_between(matched_before, stamp_of(odometry))
            self.assertTrue(any(odometry.pose.covariance),
                            'the step at %s carries a covariance of zeros, '
                            'so dividing it proves nothing'
                            % (stamp_of(odometry),))
            for index, (pose, twist) in enumerate(
                    zip(odometry.pose.covariance, odometry.twist.covariance)):
                self.assertTrue(
                    math.isclose(twist, pose / interval ** 2,
                                 rel_tol=ROUNDING_TOLERANCE),
                    'entry %d at %s: twist %r, pose %r over %r s squared'
                    % (index, stamp_of(odometry), twist, pose, interval))

    def test_the_estimate_covariance_fills_only_x_y_and_yaw(self):
        """
        Fill the x, y and yaw block of the pose covariance and nothing else.

        The block's variances are positive and the block is symmetric, since
        the node estimates no covariance for z, roll or pitch.
        """
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP])

        self.assertGreater(len(self.harness.poses), 0)
        covariance = self.harness.poses[-1].pose.covariance
        block = planar_block(covariance)

        for axis in range(len(block)):
            self.assertGreater(block[axis][axis], 0.0, 'axis %d' % axis)
        self.assertTrue(blocks_agree(block, transposed(block)),
                        'the block is not symmetric: %r' % block)
        self.assertEqual(outside_planar_block(covariance),
                         [0.0] * len(outside_planar_block(covariance)))

    def test_the_estimate_covariance_does_not_shrink_between_keyframes(self):
        """
        Grow the pose covariance from each keyframe to the next.

        Keyframes are off by default, so every scan is one. Each covariance is
        compared with the one before it carried to the new pose through the
        positions both poses were published at.
        """
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.51, 0.0), (3.04, 2.52, 0.0),
                    (3.06, 2.53, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP, THIRD_STAMP, FOURTH_STAMP])

        self.assertGreaterEqual(len(self.harness.poses), 3)

        for before, after in zip(self.harness.poses, self.harness.poses[1:]):
            old = planar_block(before.pose.covariance)
            new = planar_block(after.pose.covariance)
            self.assertGreater(determinant(old), 0.0,
                               'a covariance with no volume cannot shrink, '
                               'so the comparison would prove nothing')

            self.assertGreaterEqual(
                determinant(new),
                determinant(old) - ROUNDING_TOLERANCE * size_of(new) ** 3,
                'the determinant fell from %s to %s'
                % (stamp_of(before), stamp_of(after)))

            position = (after.pose.pose.position.x,
                        after.pose.pose.position.y)
            base = (before.pose.pose.position.x, before.pose.pose.position.y)
            growth = subtracted(new, carried_from_base(old, base, position))
            self.assertEqual(negative_minors(growth), [],
                             'the growth from %s to %s has a negative '
                             'direction: %r'
                             % (stamp_of(before), stamp_of(after), growth))

    def test_clearing_the_trajectory_resets_the_estimate_covariance(self):
        """
        Start the pose covariance afresh after clear_estimated_trajectory.

        Every scan is a keyframe by default, so the first pose after the call
        carries the step's own covariance, as published on the odometry.
        """
        self.harness.call('start')
        self.harness.clear()
        self.drive([(3.0, 2.5, 0.0), (3.02, 2.5, 0.0), (3.04, 2.5, 0.0)],
                   [FIRST_STAMP, SECOND_STAMP, THIRD_STAMP])

        self.assertGreaterEqual(len(self.harness.poses), 2)
        self.assertFalse(
            blocks_agree(planar_block(self.harness.poses[-1].pose.covariance),
                         planar_block(
                             self.harness.odometry[-1].pose.covariance)),
            "the pose covariance before the call is the step's own already, "
            'so a reset could not be told apart')

        self.assertTrue(self.harness.call('clear_estimated_trajectory').success)
        self.harness.clear()
        self.harness.publish(build_scan(FOURTH_STAMP, (3.06, 2.5, 0.0)))
        self.harness.spin()

        self.assertEqual(len(self.harness.poses), 1)
        self.assertEqual(len(self.harness.odometry), 1)
        self.assertTrue(
            blocks_agree(planar_block(self.harness.poses[0].pose.covariance),
                         planar_block(
                             self.harness.odometry[0].pose.covariance)),
            "the pose covariance after the call is not the step's own")

    def test_the_covariance_scales_default_to_the_fitted_values(self):
        """
        Declare both covariance scales with the values fitted on a robot.

        The parameter files ship the same two values.
        """
        names = tuple(FITTED_COVARIANCE_SCALES)
        values = parameter_values(self.harness, 'fsm_localisation', names,
                                  SERVICE_TIMEOUT)

        self.assertEqual(len(values), len(names))
        for name, value in zip(names, values):
            self.assertEqual(value.type, ParameterType.PARAMETER_DOUBLE, name)
            self.assertEqual(value.double_value,
                             FITTED_COVARIANCE_SCALES[name], name)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_node_exited_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
