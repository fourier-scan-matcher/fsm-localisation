# Covariance, for maintainers

This page holds what the [Covariance](covariance.md) page leaves out: the formulas, the choices behind them and the measurements. The code is in `match_covariance.hpp` and `match_covariance.cpp`.

## The error and its curvature

The covariance is made from the curvature of the matcher's own error. The error is the mean absolute difference between the scan and the ranges cast from the reference at a pose. The reference is the map for a correction, and the keyframe's ring of points for the odometry. The error is evaluated at the answer and at 12 poses one step away: two along each of x, y and heading, and two along each pair of axes together. Central differences of the 13 values give the 3 by 3 curvature `H`.

The code casts with the matcher's functions and draws no random number, so a later match cannot see that it ran. It is a source file of its own, so that its calls cannot change how the compiler builds the matcher under `-Ofast`.

## The steps

The position step is the larger of two lengths. The first is the median absolute range difference at the answer. The second is what the reference can resolve. For a map that is `kCurvatureStepCells`, two cells, because a cast range can be off by one cell. For a ring it is the distance between two neighbouring points at the keyframe's mean range. The heading step moves a ray end at the scan's mean range as far as the position step does.

## From the curvature to the variance

The covariance is `C = a * (h / n) * inv(H)`. Here `h` is the position step, `n` is the number of rays whose range difference is within `h`, and `a` is `map_covariance_scale` or `odometry_covariance_scale`. The factor `h / n` follows from the variance of a least absolute deviation estimate, with the density of the range differences at zero taken as `n / (2 h N)` for `N` rays. Rays that meet a person or glass add neither curvature nor count.

The matrix is split into its three directions in units of the steps. Each direction keeps its variance up to a cap. The cap is the variance of an even spread over the largest uncertainty along that direction, `w * w / 3` for a half width `w`. A direction whose curvature is zero or negative takes the cap. The scale does not multiply the cap.

## Composition

The covariance of a composed pose is `J1 C1 J1' + J2 C2 J2'`, with the Jacobians in `compositionJacobianOfBase` and `compositionJacobianOfRelative`. Three places use it.

* The accumulated pose is the keyframe's pose composed with the match. The keyframe's covariance is carried on only when a scan becomes the keyframe.
* With keyframes on, the displacement on `lo_topic` is the difference of two matches against one keyframe. The two share the errors of the keyframe's scan. Nothing estimates how much they share, so the two are taken as independent. The result is expected to be too large rather than too small (inferred).
* A correction finds the pose of the sensor, and the node publishes the pose of the robot. The covariance goes through the same step, because an uncertain heading of the sensor also moves the robot sideways.

## Matches that spent their recovery budget

`recovery_budget_spent` in `FSM::output_params` is true when the core stopped because no recovery was left. The odometry mode publishes such a match with the largest uncertainty in every direction. The amelioration mode refuses a correction by another test, `num_recoveries > max_recoveries`, which is also true when the last allowed recovery succeeded. On the recording below, no match of either mode met either test. Before the node removed the ranges below `range_min`, 326 of 22590 odometry matches had spent their budget and were published. The test on the count was true for 372, so in 46 matches the last recovery had succeeded (measured).

## Measurements on a real robot

The recording is the one of the [Covariance](covariance.md#what-a-real-robot-showed) page. Every figure is measured. A pose is inside when its squared distance from the reference, weighed by its covariance, is at most 7.815 for x, y and heading together, 5.991 for the position and 3.841 for the heading. The halves are cut by time. Each scale is the smallest on a grid of 50 values a decade that puts 95 per cent of the first half inside the joint ellipse. That gave 3467 for the corrections and 437 for the single steps, and the defaults are these two rounded to two digits.

| Mode | Scale | Half | Poses | Joint | Position | Heading |
| --- | --- | --- | --- | --- | --- | --- |
| amelioration | 1 | second | 3480 | 2.1 | 5.8 | 13.9 |
| amelioration | 3500 | first | 3189 | 95.3 | 97.2 | 96.2 |
| amelioration | 3500 | second | 3480 | 98.9 | 99.9 | 98.4 |
| odometry, single steps | 1 | second | 11281 | 1.9 | 11.0 | 15.9 |
| odometry, single steps | 440 | first | 11246 | 95.1 | 100.0 | 93.3 |
| odometry, single steps | 440 | second | 11281 | 96.9 | 100.0 | 95.0 |
| odometry, spans of 1 s | 440 | first | 3175 | 45.6 | 82.8 | 44.3 |
| odometry, spans of 1 s | 440 | second | 3480 | 57.0 | 91.1 | 58.5 |

The logged poses arrive about 12 times a second and the scans 40 times, so the reference of a single odometry step is interpolated. Each correction started from the logged pose of its own scan, which is what the node gets on the robot.

The ranges below `range_min` were removed first, as the node does. They matter for the odometry. With them, the fitted scale was 5754, and only 90.0 per cent of the single steps of the second half lay inside.

The table below gives the median error of the odometry against the logged pose, over the whole recording at the shipped settings, beside the odometry of the wheels.

| Span | Position before | Position now | Position, wheels | Heading before | Heading now | Heading, wheels |
| --- | --- | --- | --- | --- | --- | --- |
| 1 s | 20.9 cm | 6.0 cm | 0.7 cm | 7.4 degrees | 1.7 degrees | 0.2 degrees |
| 1 m | 151 cm | 31 cm | 2.7 cm | 46 degrees | 8.8 degrees | 0.6 degrees |
| 20 m | 16.9 m | 5.4 m | 0.5 m | 93 degrees | 69 degrees | 7.8 degrees |

"Before" is with the ranges below `range_min` read as walls. This scanner covers three quarters of a turn, and the odometry mode expects a whole turn.

## What it costs

The estimate casts 13 times for each match. In a benchmark on 21 scans of the recording, that was 9 per cent of the time of an odometry match with the angular ray search, and 11 per cent with the windowed one (measured).

The recording was also played at its own pace, 40 scans a second, into the node before this work and into the node with the covariance and the check of `range_min`, both at the same time and each on a processor of its own (measured).

| Node | Dropped scans, of 22591 | Median match time | 95th percentile |
| --- | --- | --- | --- |
| before | 7063 | 16.4 ms | 68.3 ms |
| now | 882 | 15.9 ms | 34.2 ms |

The node now drops fewer scans because the ranges below `range_min` no longer cause recoveries. With a scanner that reports no such ranges, expect the cost of the estimate and not this gain (inferred).

## Known limits

* A jump in the wheel odometry can settle a match on a wrong minimum, and that pose gets a covariance as tight as a right one (inferred). This measurement would settle it. On the rb1 recording with `start_from_wheel_odometry` on, compare two shares of matches whose error against the logged pose lies outside their own 95 per cent ellipse: the share for the matches that followed a jump of the wheels, and the share for the rest.
* `Matcher::process` is not given `range_max`, so it cannot tell a miss that is reported as that number from a wall. The [Covariance](covariance.md#what-it-does-not-see) page gives the measured effect.
* With range noise, an open corridor often does not reach the largest uncertainty along it.
