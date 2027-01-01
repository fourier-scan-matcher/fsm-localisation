<h1 align='center' style="text-align:center; font-weight:bold; font-size:2.0em;letter-spacing:2.0px;"> FSM: Correspondenceless scan-matching of panoramic 2D range scans </h1>

<div align="center">

[![ieeexplore.ieee.org](https://img.shields.io/badge/IEEE/RSJ_IROS_2022_paper-00629B)](https://ieeexplore.ieee.org/stamp/stamp.jsp?tp=&arnumber=9981228)
[![youtube.com](https://img.shields.io/badge/1'_presentation-YouTube-FF0000)](https://www.youtube.com/watch?v=hB4qsHCEXGI)
[![github.com](https://img.shields.io/badge/pdf_presentation-333333)](https://mozilla.github.io/pdf.js/web/viewer.html?file=https://raw.githubusercontent.com/phd-li9i/fsm_presentation_iros22/master/main.pdf)
[![build.ros2.org](https://build.ros2.org/job/Ldev__fsm_localisation__ubuntu_resolute_amd64/badge/icon?subject=lyrical-devel)](https://build.ros2.org/job/Ldev__fsm_localisation__ubuntu_resolute_amd64/)

</div>

`fsm_localisation` is a ROS 2 package written in C++ that matches 2D lidar scans. One node, two modes, one matcher underneath both.

**Odometry mode** matches each scan against the one before it or, with keyframes on, against a scan that it keeps, and reports how far the sensor moved. No map and no pose estimate are needed.

**Amelioration mode** matches a scan against an occupancy grid and reports where the sensor actually was, correcting a pose estimate somebody else produced.

Both modes match without establishing correspondences between the scans, by leveraging the periodicity of the range signal. [Background](doc/background.md) explains how, and why that makes FSM robust against sensor noise and against the distance between poses.

<p align="center">
  <img src="https://i.imgur.com/hUsBImy.png">
</p>

The odometry mode was taken over from [`fsm_lidar_odometry`](https://github.com/fourier-scan-matcher/fsm-lidar-odometry). [Coming from fsm_lidar_odometry](doc/coming-from-fsm-lidar-odometry.md) lists what a caller has to change. [Upgrading from version 1.0.0](doc/upgrading-from-1.0.0.md) lists what to check after an upgrade, and [Upgrading from the ROS 1 version](doc/upgrading-from-ros1.md) lists what changed since ROS 1.

Table of Contents
=================

* [Requirements](#requirements)
* [Installation](#installation)
* [Run](#run)
* [Input and output](#input-and-output)
* [Parameters](#parameters)
* [Troubleshooting](#troubleshooting)
* [Performance](#performance)
* [Licensing](#licensing)
* [Citation](#citation)
* [Further documentation](#further-documentation)

## Requirements

* ROS 2 Lyrical
* A compiler with C++23
* FFTW3, CGAL and Eigen3. All three are declared in the package manifest, so `rosdep` fetches them.
* A 2D lidar. The odometry mode expects a sensor whose field of view is 360 degrees. The amelioration mode also reads a sensor that covers less, provided the scan is centred on the sensor's heading. [Sensors that do not see all the way round](doc/parameters.md#sensors-that-do-not-see-all-the-way-round) gives the detail.
* Current ROS packages. `tf2_ros` 0.45.10 and Fast DDS 3.6.2 have faults that can make a node hang or crash while it ends. [Faults of two ROS libraries](doc/troubleshooting.md#faults-of-two-ros-libraries) names the versions without these faults.

## Installation

The package is released for ROS 2 Lyrical. This command installs the released version:

```bash
sudo apt install ros-lyrical-fsm-localisation
```

A build from these sources, with Docker or without it, gives the newest version. The image `li9i/fsm-localisation:lyrical` on Docker Hub is not rebuilt at each change, so it can be older than these sources.

### With Docker

The image carries ROS 2 Lyrical, every dependency and a built workspace, so the host needs nothing but Docker. It is a runtime image with no visualisation or simulation tools, which keeps it a little over two gigabytes.

```bash
docker compose -f docker/docker-compose.yml build
```

`docker/shared-input` and `docker/shared-output` on the host are mounted into the container, for feeding it a recording and taking one back.

### From source

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <this repository>
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select fsm_localisation
```

[Building](doc/building.md) describes the Docker image, two build options for comparing builds, and how to link the matcher from your own package.

## Run

### Launch

The odometry mode is what the launch file does with no arguments:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch fsm_localisation fsm_localisation.launch.xml
```

The amelioration mode needs its own parameter file and a name of its own:

```bash
ros2 launch fsm_localisation fsm_localisation.launch.xml \
  node_name:=fsm_localisation_amelioration \
  params:=$(ros2 pkg prefix --share fsm_localisation)/config/params_amelioration.yaml
```

With Docker, in either mode, start the container and then launch into it:

```bash
docker compose -f docker/docker-compose.yml up -d
docker compose -f docker/docker-compose.yml exec --user fsm_localisation \
  fsm_localisation bash -lc 'ros2 launch fsm_localisation fsm_localisation.launch.xml'
```

Both `--user fsm_localisation` and `bash -lc` are needed, because only the login shell of that user has the workspace on its path.

**`mode` has no default.** A node that does not know which of the two things it does refuses to start and exits rather than guess. Anything launching this node must set it, which in practice means passing one of the two parameter files.

The launch file takes three arguments. `namespace` defaults to `/`, `node_name` defaults to `fsm_localisation`, and `params` defaults to `config/params_odometry.yaml`.

### Both modes at once

Run the two launch commands above side by side. Two nodes may not share a name, which is what `node_name` is for. Each mode must also use its own parameter file, because the two files publish on different topics. [The two parameter files](doc/parameters.md#the-two-parameter-files) explains why, and why this also works on a robot whose transform tree places the sensor.

### Call

Launching puts the node into stand-by. It processes nothing until told to. To start:

```bash
ros2 service call /fsm_localisation/start std_srvs/srv/Trigger
```

## Input and output

The executable is `fsm_localisation_interface_node` in both modes. It runs on a multi-threaded executor, so `stop` is answered while a scan is being matched. In the odometry mode, `clear_estimated_trajectory`, `set_initial_pose` and a `start` after a stop wait until that match is published.

Every service is node relative, so it follows the name of the node. The names below assume the default name `fsm_localisation`. Every service takes `std_srvs/srv/Trigger` and returns a success flag and a message.

### Odometry mode

| Direction | Topic | Type | What |
| --- | --- | --- | --- |
| in | `scan_topic` | `sensor_msgs/msg/LaserScan` | 2D scans, each taken as a whole turn |
| in | `initial_pose_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | optional. One message is read from it when `set_initial_pose` is called, and nothing listens to it otherwise |
| out | `pose_estimate_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | the pose accumulated from every match so far, relative to `global_frame_id`, with the covariance accumulated along with it |
| out | `path_estimate_topic` | `nav_msgs/msg/Path` | the whole estimated trajectory, relative to `global_frame_id` |
| out | `lo_topic` | `nav_msgs/msg/Odometry` | the displacement since the last matched scan, and the velocity over that time, each with its covariance. The `child_frame_id` is the frame of the scan |
| out | transform | `lo_frame_id` <- `base_frame_id` | the displacement since the last matched scan. `base_frame_id` is a frame of the node's own by default |

Every message is stamped with the timestamp of the scan that produced it, so a replay of a recording gives the same stamps every time. A scan whose stamp is not later than that of the last matched scan gets a pose but no velocity. [What the odometry mode publishes](doc/parameters.md#what-the-odometry-mode-publishes) gives the detail.

The node estimates each covariance from the match itself. Its size was fitted on the recording of one robot and holds for single steps. The covariances of several steps must not simply be added up, because the sum is too small. [Covariance](doc/covariance.md) says how the covariance is made, what the robot showed, and how to fit the scale to your own.

| Service | What |
| --- | --- |
| `fsm_localisation/start` | commences node functionality. After a stop, the node does not continue the motion from before the stop |
| `fsm_localisation/stop` | halts node functionality, and the node remains alive |
| `fsm_localisation/clear_estimated_trajectory` | clears the estimated poses and returns the accumulated pose to the origin, with a covariance of zero |
| `fsm_localisation/set_initial_pose` | waits for one message on `initial_pose_topic`, for as long as it takes, and sets the initial pose and its covariance from it. One call waits at a time, and a second call is answered at once, without success |

### Amelioration mode

An estimate arrives, and the node reports where the sensor actually was. A scan on its own causes nothing to happen. The newest scan is held until an estimate asks for it. [How the amelioration mode reads the map](doc/background.md#how-the-amelioration-mode-reads-the-map) explains how this mode differs from cbgl.

| Direction | Topic | Type | What |
| --- | --- | --- | --- |
| in | `scan_topic` | `sensor_msgs/msg/LaserScan` | 2D scans of a whole turn or less, centred on the sensor's heading |
| in | `map_topic` | `nav_msgs/msg/OccupancyGrid` | the map to match against. Subscribed transient local at depth one, so a map latched before the node started arrives on subscription. A second map replaces the first, and a correction already running finishes against the map it started with |
| in | `pose_estimate_input_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | the estimates to correct. Each one arriving triggers a correction |
| out | `pose_estimate_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | the corrected estimate. With `covariance_source` at `estimate`, the default, it carries a covariance that the node estimates from the match. With `copy` it carries the covariance of the estimate it corrected, unchanged |
| out | `map_scan_topic` | `sensor_msgs/msg/LaserScan` | optional. The scan the corrected pose would see, cast from the map along the scan's own rays. Empty publishes nothing |
| out | transform | `global_frame_id` <- `estimate_frame_id` <- `correction_frame_id` | the estimate as it arrived, then the correction alone. Composing the two gives the corrected robot pose |

The two frames of the transform exist only to carry the answer of this node, so that no frame in an existing tree gains a second parent.

**A transform is required.** `robot_frame_id` is looked up against the frame of the scan, so that the matcher knows where the sensor sits on the robot. Without that transform in the tree, every correction is refused.

| Service | What |
| --- | --- |
| `fsm_localisation/start` | commences node functionality |
| `fsm_localisation/stop` | halts node functionality, and the node remains alive |
| `fsm_localisation/correct_once` | corrects the estimate the node already holds, once, and returns the outcome in its message. It does not wait for a fresh estimate |

## Parameters

There are two files under `config/`, one per mode: `params_odometry.yaml` and `params_amelioration.yaml`. Both are commented at length. Only the settings of the running mode are read.

A parameter outside its permitted range is refused at start-up with a sentence naming the setting and the value it was given, and the process exits with one rather than aborting. A topic name of the running mode that is empty, or that no topic can have, is refused in the same way. Only `map_scan_topic` may be empty.

[Parameters in detail](doc/parameters.md) gives the reasons behind several settings and the measurements that support them.

### Shared by both modes

| Parameter | Description | Default |
| --- | --- | --- |
| `mode` | `odometry` or `amelioration`. No default; the node refuses to start without it | none |
| `scan_topic` | where 2d scans are published | `/base_scan` |
| `pose_estimate_topic` | where this node's answer is published. Both modes publish a `geometry_msgs/msg/PoseWithCovarianceStamped` | `<node name>/pose_estimate` |
| `global_frame_id` | the global frame, for example `map` | `map` |
| `base_frame_id` | the frame that the odometry mode places in `lo_frame_id`. By default it is a frame of the node's own, so that the sensor's frame gains no second parent. The amelioration mode does not use it | `<node name>/sensor` in the odometry mode, `base_laser_link` in the amelioration mode |
| `size_scan` | The number of rays that a scan is matched at. `0` matches every ray that the scan carries, so a sensor with 3600 rays is matched at 3600. Any other number reduces every scan to that many rays. A lower number makes a match faster | 0 |
| `num_iterations` | How long the matcher works on the position at each pass. Inputs that lie further apart need a higher value, and a higher value takes more time | 2 |
| `xy_bound` | How far from its first start a match may start again after it went wrong, along x and along y, in metres. With 0.2 the new start is drawn up to 0.2 m to either side. It does not limit how far a match moves the pose | 0.2 |
| `t_bound` | How far the new start may be turned from the first one, in radians. pi/4 is 45 degrees | pi/4 |
| `max_recoveries` | How many times one match may start again before it gives up. A lower number makes the slowest matches faster | 10 |
| `max_uncertainty_xy` | The largest uncertainty in position that an estimated covariance can state, in metres, as the half width of an even spread. A direction in which the match tells nothing takes the variance of that spread. Must be greater than zero | 0.2 |
| `max_uncertainty_t` | The same in heading, in radians | pi/4 |
| `rng_seed` | The seed of the random new starts. `0` draws them from hardware entropy, as always. Any other value makes every match start from the same random numbers, so a match with the same input gives the same result | 0 |
| `scan_qos_reliability` | `reliable` or `best_effort`. Sensor drivers commonly publish `best_effort`, and a mismatched subscription receives nothing at all | `reliable` |
| `scan_qos_depth` | subscription queue depth | 1 |
| `tf_lookup_timeout` | seconds to wait for a transform. The amelioration mode waits for the placement of the sensor on the robot. The odometry mode reads this setting only with `start_from_wheel_odometry` | 0.1 |

Frame ids carry no leading slash, because tf2 rejects one.

`size_scan` is the setting to lower when matching cannot keep up. Any value other than `0` reduces every scan to that many rays and refuses a scan that carries fewer. [`size_scan`](doc/parameters.md#size_scan) explains how the size is settled in each mode.

A seeded `rng_seed` fixes the random new starts, but it does not by itself make two runs of the node the same. [`rng_seed`](doc/parameters.md#rng_seed) gives the detail.

### Odometry mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `initial_pose_topic` | optional. Where an initial pose estimate may be provided | `<node name>/initial_pose` |
| `path_estimate_topic` | where the whole trajectory estimate is published | `<node name>/path_estimate` |
| `lo_topic` | where the odometry estimate is published | `<node name>/lo` |
| `lo_frame_id` | the odometry frame | `lo` |
| `keyframe_distance` | how far, in metres, the sensor has to move before a scan becomes the new keyframe, which is the scan that the next scans are matched against. `0` switches keyframes off, whatever `keyframe_angle` is | 0.0 |
| `keyframe_angle` | how far, in radians, the sensor has to turn for the same. `0` switches keyframes off, whatever `keyframe_distance` is | 0.0 |
| `start_from_previous_motion` | start each match where the scan would lie if the sensor repeated its last motion, scaled by the time since the last matched scan. Set `max_speed` and `max_turn_rate` with it | false |
| `start_from_wheel_odometry` | start each match from the motion of the sensor in `odom_frame_id` since the last matched scan, read from the transform tree. Without that motion, the match starts as if this setting were off | false |
| `odom_frame_id` | the frame of the wheel odometry, read only with `start_from_wheel_odometry` | `odom` |
| `max_speed` | the fastest the sensor can move, in m/s. A match that moves it faster since the last matched scan is refused, and the scan gets no pose. `0` sets no limit | 0.0 |
| `max_turn_rate` | the fastest the sensor can turn, in rad/s, refused in the same way. `0` sets no limit | 0.0 |
| `odometry_covariance_scale` | the factor that the covariance of each match is multiplied by. Must be greater than zero. The default was fitted on one robot | 440.0 |

The shipped odometry configuration leaves keyframes, the two other starts and the two limits off, so each scan is matched against the one before it. If you switch keyframes on, lower `size_scan` too. [Keyframes](doc/parameters.md#keyframes) gives the measured errors with and without them. [The start of an odometry match](doc/parameters.md#the-start-of-an-odometry-match) and [`max_speed` and `max_turn_rate`](doc/parameters.md#max_speed-and-max_turn_rate) describe the other settings and their limits.

### Amelioration mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `map_topic` | the map to match against | `/map` |
| `pose_estimate_input_topic` | the estimates to correct | `/amcl_pose` |
| `map_scan_topic` | optional. Where the scan cast from the map is published. Empty publishes nothing | `<node name>/map_scan` |
| `map_scan_method` | `ray_marching`, `bresenham` or `cddt`. Which algorithm casts a ray into the map | `ray_marching` |
| `occupancy_threshold` | a cell at or above this, on the nought to one hundred scale, is blocked | 65 |
| `robot_frame_id` | the robot's own frame, which is what an incoming estimate places | `base_footprint` |
| `estimate_frame_id` | the frame the estimate as it arrived is broadcast to | `<node name>/estimate` |
| `correction_frame_id` | the frame the correction alone is broadcast to | `<node name>/corrected` |
| `covariance_source` | where the corrected estimate takes its covariance from. `estimate` takes it from the match, and `copy` keeps the covariance of the incoming estimate | `estimate` |
| `map_covariance_scale` | the factor that the estimated covariance is multiplied by. Must be greater than zero. Only `estimate` uses it. The default was fitted on one robot | 3500.0 |

The sensor's frame for a correction is read off the scan message. [`map_scan_method`](doc/parameters.md#map_scan_method) compares the three casters.

### Settings of the method, best left as they are

These settings belong to the matching method, and both modes read them. You should not need to change them, which is why they stand last here and in both shipped files. The node works with the shipped values as they are.

| Parameter | Description | Default |
| --- | --- | --- |
| `min_magnification_size` | How finely the matcher resolves the turn at the start of a match. A value of m compares at 2^m times as many directions as the scan has rays | 0 |
| `max_magnification_size` | How finely it resolves the turn at the end. With 3 and a scan of 360 rays, that is an eighth of a degree. Larger values give more accuracy and take more time | 3 |
| `max_counter` | The most passes that a match makes at one value of the magnification before it moves on to the next. A lower number makes the slowest matches faster | 200 |
| `ray_search` | `angular` or `windowed`. How the matcher finds the wall that each ray meets. `windowed` is kept only so that a run can be compared with older published results | `angular` |
| `enforce_early_gearup` | Jumps straight to the maximum magnification once the rotation criterion passes 0.99999, which saves time on a match that is going well | false |
| `enforce_translation_bound` | Gives up on a try whose position has moved more than `xy_bound` plus 0.01 m from where its pass started. With an `xy_bound` of 0.2 that is 0.21 m | false |
| `recover_on_failed_sift` | Starts a match again when every candidate turn fails its trial move. Off, the match carries on with the turn of a try that failed | false |

The shipped amelioration configuration turns `enforce_early_gearup` and `recover_on_failed_sift` on. The shipped odometry configuration leaves all three switches off. [The three matcher switches](doc/parameters.md#the-three-matcher-switches) gives the reasons.

## Troubleshooting

When no scan ever seems to arrive in either mode, check `scan_qos_reliability` against what the sensor driver publishes.

A scan in the odometry mode can arrive and still get no pose. [Why a scan gets no pose](doc/troubleshooting.md#why-a-scan-gets-no-pose) lists the reasons.

A refused correction in the amelioration mode publishes no pose, and the reason is returned as a sentence. The table below lists the most common reasons. [Why a correction is refused](doc/troubleshooting.md#why-a-correction-is-refused) lists all of them.

| Reason | What to check |
| --- | --- |
| the node holds no map, or no scan, yet | `map_topic` and `scan_topic`, and `scan_qos_reliability` |
| the scan is not centred on the sensor's heading | `angle_min` and `angle_increment` of the scan |
| the estimate names a frame other than the map's | the frame of the incoming estimate against the frame of the map |
| the sensor's placement cannot be read from the transform tree | the transform between `robot_frame_id` and the frame of the scan |
| the estimate is not on free space | the estimate, which is outside the map or on a blocked cell |

## Performance

`size_scan` is the setting to lower when a match takes too long. A correction against a map is cheaper than an odometry match against the previous scan. What the map costs is accuracy, at about a fifteenth of a cell. [Performance](doc/performance.md) gives the measured figures.

## Licensing

This package is MIT. See [LICENSE](LICENSE). A redistributed binary carries GPL v3 terms through CGAL and FFTW, and the vendored ray casting is Apache 2.0. [Licensing](doc/licensing.md) gives the full reading.

## Citation

The article below, from the 2022 IEEE/RSJ International Conference on Intelligent Robots and Systems, presents the theory and the experimental performance of FSM. [Background](doc/background.md) holds a figure of the key results and a one minute summary video.

```bibtex
@INPROCEEDINGS{9981228,
  author={Filotheou, Alexandros and Sergiadis, Georgios D. and Dimitriou, Antonis G.},
  booktitle={2022 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  title={FSM: Correspondenceless scan-matching of panoramic 2D range scans},
  year={2022},
  pages={6968-6975},
  doi={10.1109/IROS47612.2022.9981228}}
```

## Further documentation

* [Background](doc/background.md) explains how FSM matches without correspondences, and how the amelioration mode reads the map.
* [Building](doc/building.md) describes the Docker image, the build options for comparing builds, how to use this package as a dependency of your own package, and the build that traces where the time goes.
* [Covariance](doc/covariance.md) explains how the covariance of each pose is estimated, how it compares with the errors of a real robot, and what it does not see. [Covariance, for maintainers](doc/covariance_maintenance.md) holds the formulas and the measurements.
* [Parameters in detail](doc/parameters.md) gives the reasons behind several settings and the measurements that support them.
* [Troubleshooting](doc/troubleshooting.md) lists every reason for a refused correction and for a scan without a pose, and describes faults of two ROS libraries.
* [Performance](doc/performance.md) describes what the map costs and what it bounds.
* [The borrowed ray casting](doc/ray-casting.md) describes where the ray casting comes from and what was corrected in it.
* [Licensing](doc/licensing.md) gives the licence of the sources and the obligations of a redistributed binary.
* [Upgrading from version 1.0.0](doc/upgrading-from-1.0.0.md) lists what a user of version 1.0.0 has to check.
* [Coming from fsm_lidar_odometry](doc/coming-from-fsm-lidar-odometry.md) lists what a caller of `fsm_lidar_odometry` has to change.
* [Upgrading from the ROS 1 version](doc/upgrading-from-ros1.md) lists every changed behaviour and every corrected defect.
* [FOLLOWUP.md](FOLLOWUP.md) records known gaps and deferred work.
