# Coming from fsm_lidar_odometry

The odometry mode was taken over from [`fsm_lidar_odometry`](https://github.com/fourier-scan-matcher/fsm-lidar-odometry), at commit `d343895c73cb535b40a758b3f86a6cfee01574a5`, and renamed. This page shows that the matcher was the same code at that time, names what changed in it since, and lists what a caller has to change.

## The matcher was taken over as the same code

The comparisons in this section were made in August 2026, before version 1.0.0.

The matcher was not merely equivalent, it was the same code. Every step of that work that touched the core compared disassembly before and after. Where anything moved, all 97 match steps of three recorded scenarios ran through both builds at full hexadecimal precision.

Driven over the recordings that the proof tree of `fsm_lidar_odometry` holds, the two packages agreed to fourteen decimal places on every published quantity, with every orientation and every timestamp identical.

In that work the core gained one thing and nothing else: a reference handle, so that the matcher can be handed either a ring of points or an occupancy grid. The ring path through it was unchanged, which is what the comparisons above establish.

## What changed in the odometry since

* Version 1.0.0 corrected how the spectrum of an odd number of rays is read. A scan with an odd number of rays therefore gives another answer than in `fsm_lidar_odometry`.
* Version 1.1.0 added keyframes, two other starts of a match and two speed limits. The shipped odometry configuration leaves them off. [Parameters in detail](parameters.md#keyframes) describes them.
* Version 1.1.0 also corrected the velocity on `lo_topic` after a scan without a pose. [Upgrading from version 1.0.0](upgrading-from-1.0.0.md) lists this and the other corrections.
* The version after 1.1.0 publishes a covariance with every pose, where `fsm_lidar_odometry` publishes zeros. `pose_estimate_topic` therefore changed its type to `geometry_msgs/msg/PoseWithCovarianceStamped`. [Covariance](covariance.md) describes it.

## What a caller has to change

* **The package is `fsm_localisation`.** The node, the executable, the launch file, the include directory, the C++ namespace and the default node name all followed.
* **`mode` must be set.** There is no default. Anything launching this node must give it, which in practice means one of the two parameter files.
* **`config/params.yaml` is now two files**, `params_odometry.yaml` and `params_amelioration.yaml`, keyed by the wildcard `/**:` rather than by node name.
* **The four service names changed**, because they are node relative and therefore follow the name of the node. `fsm_lidar_odometry/start`, `/stop`, `/clear_estimated_trajectory` and `/set_initial_pose` are now `fsm_localisation/start` and so on. Their types are unchanged. Since version 1.1.0, `set_initial_pose` lets one call wait at a time, and `start` after a stop does not continue the motion from before the stop.
* **The default topic names changed**, because they are built from the own name of the node. What was `fsm_lidar_odometry/pose_estimate` is now `fsm_localisation/pose_estimate`, and the same holds for `path_estimate`, `lo` and `initial_pose`. `scan_topic` still defaults to `/base_scan`. Anything setting these explicitly is unaffected.
* **The default of `base_frame_id` changed** in version 1.1.0, from `base_laser_link` to `<node name>/sensor`, and the `child_frame_id` on `lo_topic` is now the frame of the scan. [What the odometry mode publishes](parameters.md#what-the-odometry-mode-publishes) says when to set `base_frame_id` to the frame of the sensor.
* **The entry point of the matcher is `FSM::Match::fmt`.** It was `fmtdbh`. This matters only to code that drives the core directly rather than through the node.
