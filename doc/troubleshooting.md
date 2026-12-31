# Troubleshooting

This page lists every reason for a refused correction in the amelioration mode and for a scan without a pose in the odometry mode. It also describes faults of two ROS libraries that a node of this package can meet. [Troubleshooting](../README.md#troubleshooting) in the README covers the most common reasons for a refused correction and what to check for each.

## Why a correction is refused

Every refusal is returned as a sentence.

### Refused by the node

Before it matches, the node refuses a correction for these reasons:

* the node holds no map, or no scan, yet
* the scan spans more than a whole turn, or is not centred on the heading of the sensor, or its first angle is not a number
* the estimate names a frame other than the frame of the map
* the position of the estimate is not finite, or its orientation carries no heading
* the estimate is stamped before zero
* the placement of the sensor on the robot cannot be read from the transform tree, or carries no heading

### Refused by the matcher

The matcher then refuses for six reasons:

* the scan is too short to match
* the scan carries no usable range. A range is not usable when it is zero, infinite, not a number, or below the `range_min` of the scan
* the aperture of the scan is not something a sensor can cover
* the estimate is not on free space, which covers both a position outside the map and one on a blocked cell
* every ray cast from the estimate came back at maximum range, so the estimate sees nothing of the map
* the match spent its whole recovery budget without settling

The last reason is deliberately conservative. A match that needed every recovery it was allowed is refused even where the last attempt happened to converge, because from outside the matcher those two cases cannot be told apart.

### Unknown cells

A cell that no sensor has ever seen blocks a ray, whatever `occupancy_threshold` is set to. The matcher may not walk into territory that the map says nothing about.

## Why a scan gets no pose

In the odometry mode, these scans give no pose, no message on `lo_topic` and no transform:

* the first scan, because there is no scan to match it against
* a scan that arrives while the node is stopped
* a scan stamped before zero
* a scan with fewer rays than `size_scan`
* a scan with no valid range. A range is not valid when it is zero, infinite, not a number, or below the `range_min` of the scan
* a scan whose match moves or turns the sensor faster than `max_speed` or `max_turn_rate`
* a scan whose match started outside the keyframe, as [The start of an odometry match](parameters.md#the-start-of-an-odometry-match) explains

The node writes a warning for each of these reasons except the first scan and a scan with no valid range. For the last two reasons it warns at most once every 10 s. The node keeps its pose and its keyframe, so the next scan is matched as usual.

## Faults of two ROS libraries

These two faults are in ROS libraries and not in this package.

With `tf2_ros` 0.45.10, a node that is destroyed right after it made its transform listener can hang. Version 1.0.0 of this package can meet this fault when it refuses to start in the amelioration mode. With the code before the correction, 34 of 320 starts with an unusable topic name stayed alive and silent, where they should exit with code 1 (measured). Since version 1.1.0 the node makes the listener last, so a refused start no longer meets this fault.

With Fast DDS 3.6.2, a node can crash while its process exits. This can still happen.

In a stress test with these two library versions, on the code before the correction, 7 of 240 runs hung. With `ros-lyrical-tf2-ros` 0.45.12 and `ros-lyrical-fastdds` 3.6.3, all 240 runs passed (measured). If your versions are older, upgrade the ROS packages:

```bash
sudo apt update && sudo apt upgrade
```
