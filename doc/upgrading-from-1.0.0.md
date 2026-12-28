# Upgrading from version 1.0.0

This page lists what a user of version 1.0.0 has to check after an upgrade to version 1.1.0. The [changelog](../fsm_localisation/CHANGELOG.rst) lists every change.

With the shipped `params_odometry.yaml`, the odometry mode matches each scan against the one before it, as version 1.0.0 did. Keyframes, the two other starts of a match and the two speed limits are new and off by default. [Parameters in detail](parameters.md#keyframes) describes them.

## The odometry transform places a frame of the node's own

In version 1.0.0, `base_frame_id` defaulted to `base_laser_link`. In the odometry mode it now defaults to `<node name>/sensor`, and the shipped file sets `fsm_localisation/sensor`.

With the old default, a sensor named `base_laser_link` lost its place on the robot when the odometry node published its transform. In a test with both modes side by side, the first correction after a step of the odometry was then refused (measured). Now both modes work side by side with the shipped files.

If you used the transform to place the sensor, set `base_frame_id` to the frame of the sensor. Do this only when nothing else places that frame.

## The messages on `lo_topic` name the frame of the scan

The `child_frame_id` of these messages is now the frame of the scan that produced them. Version 1.0.0 named `base_frame_id` there. The messages change for you if the two names are different.

## The services behave differently in three cases

* `set_initial_pose` lets one call wait at a time. A second call is answered at once, without success, and with the message that a call is already waiting. In version 1.0.0 every call waited, and each one added a second node to the graph.
* A `stop` that arrives during `clear_estimated_trajectory` now holds. In version 1.0.0 it could be undone.
* `clear_estimated_trajectory` and `set_initial_pose` wait until a running match is published. In version 1.0.0 they could change the pose during the match.

## Unusable topic names stop the node at start-up

Every topic name of the running mode is now checked when the node starts. The node refuses a name that no topic can have, names the setting and exits with code 1. Version 1.0.0 found an unusable `initial_pose_topic` only when `set_initial_pose` was called.

## Corrected faults

* The velocity on `lo_topic` was too large after a scan without a pose, because the displacement and the time were counted from different scans. In a test with one scan without a valid range, it was 0.3998 m/s where 0.1999 m/s was right (measured).
* In the amelioration mode, a node that refused to start could hang. [Faults of two ROS libraries](troubleshooting.md#faults-of-two-ros-libraries) gives the detail.

## Code that uses the matcher

`Parameters` and `MatchResult` have new members, so compile each dependent package again.

`Matcher::process` takes two optional arguments, the wheel motion and the stamp of the scan in seconds. A call with the ranges alone compiles as before. Without a stamp, `max_speed` and `max_turn_rate` have no effect, and the matcher does not scale the previous motion.

`MatchError` has two new values, `implausible_motion` and `start_outside_reference`. `FSM::output_params` has the new flag `start_outside_reference`. When that flag is set, the pose that `FSM::Match::fmt` returns is only the start of the match.
