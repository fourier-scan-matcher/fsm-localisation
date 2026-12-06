# Coming from fsm_lidar_odometry

The odometry mode **is** [`fsm_lidar_odometry`](https://github.com/fourier-scan-matcher/fsm-lidar-odometry), taken from commit `d343895c73cb535b40a758b3f86a6cfee01574a5` and renamed. This page shows how that is established and lists what a caller has to change.

## The matcher is the same code

The matcher is not merely equivalent, it is the same code. Every step of this work that touched the core compared disassembly before and after. Where anything moved, all 97 match steps of three recorded scenarios ran through both builds at full hexadecimal precision.

Driven over the recordings that the proof tree of `fsm_lidar_odometry` holds, the two packages agree to fourteen decimal places on every published quantity, with every orientation and every timestamp identical.

The core gained one thing and nothing else: a reference handle, so that the matcher can be handed either a ring of points or an occupancy grid. The ring path through it is unchanged, which is what the comparisons above establish.

## What a caller has to change

* **The package is `fsm_localisation`.** The node, the executable, the launch file, the include directory, the C++ namespace and the default node name all followed.
* **`mode` must be set.** There is no default. Anything launching this node must give it, which in practice means one of the two parameter files.
* **`config/params.yaml` is now two files**, `params_odometry.yaml` and `params_amelioration.yaml`, keyed by the wildcard `/**:` rather than by node name.
* **The four service names changed**, because they are node relative and therefore follow the name of the node. `fsm_lidar_odometry/start`, `/stop`, `/clear_estimated_trajectory` and `/set_initial_pose` are now `fsm_localisation/start` and so on. Their types and their behaviour are unchanged.
* **The default topic names changed**, because they are built from the own name of the node. What was `fsm_lidar_odometry/pose_estimate` is now `fsm_localisation/pose_estimate`, and the same holds for `path_estimate`, `lo` and `initial_pose`. `scan_topic` still defaults to `/base_scan`. Anything setting these explicitly is unaffected.
* **The entry point of the matcher is `FSM::Match::fmt`.** It was `fmtdbh`. This matters only to code that drives the core directly rather than through the node.
