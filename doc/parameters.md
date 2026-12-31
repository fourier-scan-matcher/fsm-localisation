# Parameters in detail

This page gives the reasons behind several settings and the measurements that support them. The tables of every setting, with its meaning and its default, are in [Parameters](../README.md#parameters) in the README.

## The two parameter files

Both parameter files are keyed by the wildcard `/**:` rather than by a node name. So a file applies whatever the node is called, and renaming the node cannot silently drop every setting in it.

Only the settings of the running mode are read. That is what lets one file serve a mode while carrying nonsense for the other.

The two files carry different topic names for the same setting. Both modes publish a pose on `pose_estimate_topic`, and the two poses mean different things. The odometry mode publishes the pose of the sensor since the start, and the amelioration mode publishes the pose of the robot in the map. If both nodes ran from the topics of one file, the two would land on one topic, and a subscriber could not tell them apart.

The two nodes also work side by side on a robot whose transform tree already places the sensor. The odometry node places a frame of its own, so the correcting node can still look up where the sensor sits on the robot. [What the odometry mode publishes](#what-the-odometry-mode-publishes) gives the detail.

## Sensors that do not see all the way round

A sensor that does not see all the way round is read in the amelioration mode. The map is read over a whole turn at the own angular spacing of the sensor, and only the part of the map that the sensor could have seen is compared.

The scan has to say what it covers, through `angle_increment` and a ray count. It also has to be centred on the heading of the sensor. A scan that spans more than a turn, or that begins somewhere else, is refused at the point of use rather than answered wrongly.

The odometry mode does not read what a scan covers. It lays every scan out over a whole turn, so it expects a sensor that sees all the way round. It does not refuse a narrower one.

## `size_scan`

`size_scan` decides how many rays a scan is matched at. `0`, the default, matches every ray the scan carries. That is the own resolution of the sensor, with nothing discarded.

In the odometry mode the first scan to arrive settles the size for the session, since two scans can only be matched against each other at one size. A later scan of a different length is resampled to that size rather than dropped. In the amelioration mode the size is settled afresh for every correction, since one correction is never compared against another.

Any other value reduces every scan to that many rays before matching, and refuses a scan that carries fewer. This is the setting to reach for when matching cannot keep up. Execution time rises faster than the ray count does, so halving the rays buys back more than half the time. If a match takes longer than the interval between its inputs, the node says so periodically and names this setting.

## `xy_bound` and `t_bound`

These two settings say how far from its first start a match may start again. A match can go wrong, for example when its position leaves the area that the map or the scan before covers. The matcher then draws a new start at random and tries again, which is a recovery. The new start lies at most `xy_bound` from the first start along x and along y, and is turned at most `t_bound` from it. With the shipped 0.2 m and pi/4, that is up to 0.2 m to either side and up to 45 degrees either way.

The two settings do not limit how far a match moves the pose. A result can lie further than `xy_bound` from its start. Only `enforce_translation_bound` brings in a limit of that kind, and both shipped files leave it off.

## `ray_search`

`ray_search` picks between two ways of finding the wall each ray meets.

`angular` offers each wall only to the rays that can reach it. It returns the nearest wall in front of every ray whatever shape the room is, and its execution time rises in step with `size_scan`.

`windowed` narrows the search for each ray to the neighbourhood of the wall that the previous ray met. It is what this algorithm shipped with, and it is kept so that a run can be compared against results published before `angular` existed. Its execution time rises with the square of `size_scan`. Where a room turns back on itself, it can return a wall standing behind the nearest one.

Measured over 13908 matches drawn from a recorded dataset at `size_scan: 360`, `angular` completes a match in 17.9 ms against 25.4 ms for `windowed`, median. The two disagree on 0.67 per cent of matches, by a median of 3.5 mm. At `size_scan: 1440` the ray casting alone is 3.2 times faster, and at 5760 it is 12.4 times faster.

## `rng_seed`

`rng_seed` decides how the recovery search draws the poses it restarts a match from. `0`, the default, draws them from hardware entropy, as this algorithm has always done. With any other value, every match or correction that needs a recovery starts from the same random numbers, on whatever thread it runs. The recoveries inside one match go on from those numbers, so each of them tries other poses.

So a match or a correction with the same input and the same settings gives the same result each time in one process. A correction that was refused is refused again when it gets the same input. With `0`, such a repeat can give another result.

A seed does not by itself make two runs of the node the same. The node may match other scans from one run to the next, because which scans it gets to depends on how fast it runs. FFTW may also pick another plan in another process. The CMake option `FSM_LOCALISATION_DETERMINISTIC_FFT=ON` prevents this, and the Docker build takes it as the argument `DETERMINISTIC_FFT=ON`. [Building](building.md) describes it.

A match that needs no recovery draws nothing, so the seed does not change it.

## The three matcher switches

`enforce_early_gearup`, `enforce_translation_bound` and `recover_on_failed_sift` are carried across from the scan-to-map matcher that this package borrows from. All three are unconditional in that matcher and absent from the odometry one.

The shipped amelioration configuration turns two of them on and leaves `enforce_translation_bound` off. On a recording from a real robot, the bound refused about a quarter of the frames whose estimate was up to 0.25 m out. It also let more wrong answers through than with the bound off.

The shipped odometry configuration leaves all three off. They default to off, since a node given neither configuration file has no mode to infer them from.

With `recover_on_failed_sift` on, a correction reaches the recovery path more often than before. With `rng_seed` at `0`, a correction that needs a recovery can differ from one run to the next, as [`rng_seed`](#rng_seed) explains.

## Keyframes

`keyframe_distance` and `keyframe_angle` decide which scan the odometry mode matches against.

A keyframe is a scan that the node keeps together with the pose the scan was taken at. The node matches each scan against the keyframe, and each match still gives a pose and the displacement from the scan before. A scan becomes the new keyframe when its match lies at least `keyframe_distance` or at least `keyframe_angle` from the old keyframe.

When the sensor moves little between two scans, the motion between them is too small to measure in full. If each scan is matched against the scan before it, that shortfall adds up. A match against an older scan has a longer motion to measure. A sensor that stands still keeps one keyframe, so small false turns do not add up.

The shipped `params_odometry.yaml` leaves keyframes off, with both settings at `0.0`. Each scan is then matched against the scan before it. One setting at `0.0` is enough to switch keyframes off, because every scan then becomes the keyframe. To switch keyframes on, give both settings a value above 0, for example 0.05 m and 0.0175 radians, which is 1 degree.

### The errors with and without keyframes

The table gives figures measured on three recorded drives of a robot, against its logged pose. The sensor gave 50 scans per second with 3600 rays each. The first figure of each pair is the median position error over one second, and the second is its 95th percentile, both in cm. With keyframes, a new keyframe came every 0.05 m or 1 degree.

| Drive | 3600 rays, no keyframes | 3600 rays, keyframes | 1200 rays, no keyframes | 1200 rays, keyframes | 900 rays, keyframes |
| --- | --- | --- | --- | --- | --- |
| 34 m | 4.7 and 15.4 to 15.8 | 3.9 and 50.6 | 28.5 and 56.6 | 3.2 and 19.7 | 2.9 and 17.8 |
| 72 m | 4.8 and 24.0 | 3.2 and 24.2 to 25.0 | 24.8 and 46.8 | 2.7 and 20.1 | 2.7 and 13.5 |
| 104 m | 6.1 and 18.0 to 18.9 | 8.0 and 84.7 | 9.5 and 61.5 | 5.7 and 57.5 | 5.3 and 15.9 |
| median time of a match | 32 to 44 ms | 42 to 49 ms | 10 to 13 ms | 18 to 22 ms | 13 to 15 ms |

The columns at 3600 rays come from the code of version 1.1.0 before its last corrections, with three runs per drive and setting. Those corrections do not change a match with these settings, which is read from the code. A range shows how far the three runs differed.

The columns at 1200 and 900 rays come from older code, with one run each and a keyframe angle of 0.01745 radians. The machine ran three runs at once at 3600 rays, and six at once at 1200 and 900 rays. At 900 rays, only the drive of 104 m was measured without keyframes. With the code of version 1.0.0 it gave 15.8 and 80.8 cm.

On a fourth recording, the robot stood still for 57 s. At 3600 rays its heading was 4.62 degrees off at the end without keyframes, and 0.00 degrees off with them (measured). On another recording of a standing robot, of 54 s, the two values were 0.11 and 0.00 degrees.

With `rng_seed` at `0`, as in these runs, a match that needs a recovery draws a random start, so two runs of one drive can end far apart. At 3600 rays, single runs of one drive ended up to 162 degrees apart in heading without keyframes. With keyframes it was up to 101 degrees. For this reason the table does not give the error at the end of a drive.

### When to switch keyframes on

Keyframes remove the false motion of a sensor that stands still. They also lowered the median error in five of the six comparisons in the table. At the full 3600 rays, however, they made the large errors much worse on two of the three drives. The shipped file matches every ray, so it leaves keyframes off.

Keyframes did best together with a lower `size_scan`. If you switch them on, set `size_scan` too, so that a match finishes within the time between two scans. For the sensor of these drives, 900 was such a value.

### Two limits of keyframes

The first limit is that a match can go wrong, and the next keyframe then keeps the error. A match can report almost no motion while the sensor moves on, for example along a corridor whose walls run with the direction of travel. A match can also settle on a wrong pose. On the drive of 104 m, this was counted when the robot went 0.30 m or more from a keyframe and the match showed less than half of that. The count was 16 at 3600 rays, 7 at 1200 rays and 4 at 900 rays (measured).

The second limit is time, because a match against an older scan takes longer. At 3600 rays every match took longer than the 20 ms between two scans, with and without keyframes. The node can drop scans that arrive during such a match. On the drive of 104 m, the node also ran alone on one processor core, at 900 rays with keyframes. There, 0.4 % of the matches took longer than 20 ms.

## The start of an odometry match

A match searches from a start, which is a guess of where the scan lies. By default the start is the pose of the keyframe. With keyframes off, that is the pose of the scan before. Two settings choose another start, and both are off by default.

### `start_from_previous_motion`

Each match starts where the scan would lie if the sensor repeated its motion between the two scans before it. That motion is scaled by the time since the last matched scan.

Set `max_speed` and `max_turn_rate` together with this setting. Without these limits, one wrong match can pass its wrong motion on to the matches after it.

In tests made before the time scaling and the speed limits were added, this setting made wrong matches fewer, but did not remove them. No measurement of the present code compares the setting on and off.

### `start_from_wheel_odometry`

Each match starts where the wheel odometry puts the scan. The node reads the place of the sensor in `odom_frame_id` from the transform tree, at the stamp of each scan. It waits for that transform for `tf_lookup_timeout` at most. While the tree holds no route between the two frames at its newest time, a scan does not wait.

A scan that the tree cannot place is matched as if this setting were off, and so is the scan after it. The node warns about this at most once every 10 s.

### When a start lies outside the keyframe

A start from the previous motion or from the wheel odometry can lie outside the area that the keyframe covers. The matcher then looks for a new start within `xy_bound`, in ten tries of a thousand draws each. When it finds none, the next step depends on the start:

* After a start from the wheel odometry, the scan is matched once more, as if `start_from_wheel_odometry` were off. The node warns about this at most once every 10 s.
* After a start from the previous motion, the scan gets no pose and the node warns. The node then forgets the previous motion, and the next match without the wheel odometry starts at the last pose.
* With keyframes, the last pose can lie outside that area too. The scan is then matched from the pose of the keyframe, which always lies inside, and the motion of that match is not continued.

So one scan is lost before the odometry goes on. With `start_from_previous_motion` on and a gap of 1000 s between two scans, one scan was refused and the next one got a pose (measured).

The node also forgets the previous motion at `~/start` after a stop, and when the stamps of the scans jump back.

### Two limits of the start from the wheel odometry

The first limit concerns stamps that jump back by more than the transform buffer holds. The scans after the jump get poses without the wheel odometry, and each one first waits the full `tf_lookup_timeout`. This was so for all six scans after a jump of 100 s, and for none after a jump of 5 s (measured).

The second limit concerns a jump of the wheel odometry that leaves the start inside the area of the keyframe. The node does not notice such a jump, and the match can settle on a wrong pose. In a simulated room of 8 by 5 m, a jump of 1 m left the pose half a turn off (measured).

`max_speed` and `max_turn_rate` do not always prevent this. They refuse the wrong match while it is faster than the limits, counted from the last matched scan, and that time grows with each refused scan. With the limits at 2 m/s and 2 rad/s and a scan every 0.1 s, 15 scans got no pose, and then the wrong pose was accepted (measured).

## `max_speed` and `max_turn_rate`

`max_speed` is the fastest the sensor can move, in m/s, and `max_turn_rate` is the fastest it can turn, in rad/s. The node compares the motion of each match with the time since the last matched scan. When the match is faster than a limit, the node refuses it and warns. The scan gets no pose, and the next scan is matched as if the refused scan had not come. `0`, the default, sets no limit.

## Scans whose stamp is not later

The stamp of a scan can be equal to that of the last matched scan, or earlier. That happens, for example, when a recording is played in a loop. Such a scan gets a pose, but the time between the two scans is not known. So its match uses no previous motion, no wheel odometry and no speed limit, and its message on `lo_topic` carries no velocity. The scans after it are timed from it.

## What the odometry mode publishes

At every matched scan, the node places `base_frame_id` in `lo_frame_id`. The transform is the displacement of the sensor since the last matched scan. It is not the pose of the sensor since the start, which is on `pose_estimate_topic`.

`base_frame_id` defaults to `<node name>/sensor`, a frame of the node's own, and the shipped file sets `fsm_localisation/sensor`. The transform tree of a robot usually places the sensor already, and tf2 keeps one parent for a frame. If the node placed the frame of the sensor too, the sensor would lose its place on the robot. A correcting node beside this one could then make no correction, and `start_from_wheel_odometry` would no longer find the sensor. The node's own frame has no route to the tree of the robot.

Set `base_frame_id` to the frame of the sensor only when this transform has to place the sensor and nothing else places that frame.

The messages on `lo_topic` name `lo_frame_id` and, as their `child_frame_id`, the frame of the scan that produced them. When the tree of the robot places that frame, a consumer can carry the velocity to the robot through the tree.

The velocity on `lo_topic` is the displacement since the last matched scan, divided by the time between the two scans. A scan between them that got no pose does not change it.

Both the displacement and the velocity carry a covariance. The covariance of the velocity is that of the displacement divided by the square of the time, and it is zero where the message carries no velocity. [Covariance](covariance.md) says how the node makes them.

## `tf_lookup_timeout`

Both modes read this setting, for two different transforms. The amelioration mode waits this long for the placement of the sensor on the robot, and then refuses the correction. The odometry mode reads the setting only with `start_from_wheel_odometry`. It is then the longest wait for the place of the sensor in `odom_frame_id`.

## `map_scan_method`

One caster is built per map, not three.

* `ray_marching` walks the true line and is the default.
* `bresenham` walks a lattice approximation of the line. That costs accuracy on a ray that meets a wall at a shallow angle.
* `cddt` precomputes a table. That costs time and memory when a map arrives. It also quantises the cast heading to half a degree, which at thirty metres is about thirteen centimetres of lateral error. That is worse than a five centimetre map.

`map_scan_method` is checked where the map is built rather than at start-up. The three names are recognised in one place, because copying the list into a second place is how the two drift apart.

## The sensor's frame in the amelioration mode

The frame of the sensor used for a correction is read off the scan message rather than from `base_frame_id`, so nothing has to be told twice what the scan already says. The amelioration mode does not use `base_frame_id`.

`robot_frame_id` is looked up against the frame of the scan, because an incoming estimate places the robot and the matcher needs to know where the sensor sits on it. The whole rotation is read, not its heading alone, so a sensor mounted upside down needs nothing set.
