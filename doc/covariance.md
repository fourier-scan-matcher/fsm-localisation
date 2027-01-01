# Covariance

Every pose that this package publishes carries a covariance, which says how uncertain the pose is. A filter that fuses the pose with other sensors weighs it by that covariance. This page explains where the covariance comes from, how it compares with the errors of a real robot, how to fit its scale to your robot, and what it does not see. [Covariance, for maintainers](covariance_maintenance.md) holds the formulas and the details of the measurements.

## What carries a covariance

| Mode | Topic | What the covariance describes |
| --- | --- | --- |
| odometry | `lo_topic`, the pose | the displacement since the last matched scan |
| odometry | `lo_topic`, the velocity | the velocity over the time between those two scans |
| odometry | `pose_estimate_topic` | the pose accumulated since the start |
| amelioration | `pose_estimate_topic` | the corrected pose of the robot in the map |

The covariance covers x, y and yaw, and the terms between them. The terms for z, roll and pitch are zero.

The amelioration mode has a choice. With `covariance_source` at `estimate`, the default, the corrected pose carries the covariance described on this page. With `copy` it keeps the covariance of the estimate that came in. The odometry mode always estimates.

## How it is made

When a match has settled, the node moves the answer a small step to each side, along x, along y and in heading, and measures how much worse the scan fits there. If the fit gets much worse, the scan holds the pose firmly in that direction, and the variance is small. If the fit hardly changes, the variance is large. In a corridor, for example, the variance along the corridor is larger than the variance across it. The pose itself does not change.

In a direction where the fit does not get worse at all, the match tells nothing. That direction takes the largest uncertainty, which `max_uncertainty_xy` and `max_uncertainty_t` set. With the shipped 0.2 m and 45 degrees, that is a standard deviation of 0.115 m and of 26 degrees.

In the odometry mode, a ray that hit nothing does not count. A ray hit nothing when the driver reports it as zero, infinity, not a number, or a range below the `range_min` of the scan. An odometry match that spent its whole recovery budget has not settled anywhere, so it takes the largest uncertainty in every direction.

The accumulated pose of the odometry mode adds up the covariance of each match, so it grows as the sensor travels. With keyframes on, it grows from one keyframe to the next. `clear_estimated_trajectory` sets it back to zero, and `set_initial_pose` starts it from the covariance of the message.

## What a real robot showed

The covariance was checked on a recording of one real robot, an rb1. It is 564 s long, with a 268 degree scanner of 1073 rays and a map of 1 cm cells. The reference was the pose that AMCL logged on the robot, so the errors of AMCL count here too. If a covariance is right, 95 per cent of the poses lie inside the 95 per cent ellipse of their own covariance, jointly in position and heading.

The size of the covariance is not known in advance, so one scale per mode was fitted on the first half of the recording. The fitted scales are the shipped defaults, 3500 for `map_covariance_scale` and 440 for `odometry_covariance_scale`. The figures below are from the second half (measured).

| What | Inside, at a scale of 1 | Inside, at the default | Median error | Median standard deviation, at the default |
| --- | --- | --- | --- | --- |
| corrections in the amelioration mode | 2.1 per cent | 98.9 per cent | 2.5 cm, 0.5 degrees | 5.7 cm, 1.3 degrees |
| single steps of the odometry mode | 1.9 per cent | 96.9 per cent | 0.2 cm, 0.05 degrees | 0.7 cm, 0.13 degrees |
| the odometry over 1 s, its steps added up | 0.0 per cent | 57.0 per cent | 6.0 cm, 1.7 degrees | 4.7 cm, 0.9 degrees |

The last two columns are taken over the whole recording. The standard deviation is the larger of x and y.

**Do not add up the covariances of single odometry steps.** The sum assumes that each step errs independently of the step before it, and on this recording it does not hold. Over one second, 43 per cent of the poses lie outside their ellipse. The covariance on `pose_estimate_topic` is such a sum, so it is too small as well. A filter that fuses every message of `lo_topic` adds the steps up in the same way, and it needs a larger scale than the default.

The factors are large because the method treats every ray as independent. Errors that many rays share, such as those of the map, do not average out as it assumes (inferred).

## How to fit the scale to your robot

The defaults come from one robot, one scanner and one map. To fit your own:

1. Record the published poses beside a reference that you trust more.
2. For each pose, take the error `e` over x, y and heading and the published covariance `C`, and work out `e' * inv(C) * e`.
3. Sort these numbers and take the one that 95 per cent of them do not exceed. Divide it by 7.815.
4. Multiply the scale by the result, and repeat, because a direction at the largest uncertainty does not follow the scale.

For example, if that number is 31.3, the result is 4, and a scale of 3500 becomes 14000. For the odometry, use the time span over which your filter adds up the steps, and not single steps.

## What it does not see

* **A match on the wrong place.** The covariance describes the answer that the match settled on. If the match settled on a wrong answer, the covariance can still be small. A jump of the wheel odometry can cause this when `start_from_wheel_odometry` is on (inferred, not measured).
* **A miss that the driver reports as `range_max`.** The odometry mode takes such a ray for a wall at that distance. In a simulated corridor with open ends, the standard deviation along the corridor was then 2.4 to 2.6 mm. It was 115 mm when the same rays were reported as zero, infinity or not a number (measured).
* **An open corridor with noisy ranges.** With noise on the ranges, an open corridor often does not reach the largest uncertainty along it.
