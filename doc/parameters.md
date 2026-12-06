# Parameters in detail

This page gives the reasons behind several settings and the measurements that support them. The tables of every setting, with its meaning and its default, are in [Parameters](../README.md#parameters) in the README.

## The two parameter files

Both parameter files are keyed by the wildcard `/**:` rather than by a node name. So a file applies whatever the node is called, and renaming the node cannot silently drop every setting in it.

Only the settings of the running mode are read. That is what lets one file serve a mode while carrying nonsense for the other.

The two files carry different topic names for the same setting. Both modes publish a pose on `pose_estimate_topic`, and the two are different message types. If both nodes ran from the topics of one file, incompatible messages would land on one topic.

## Sensors that do not see all the way round

A sensor that does not see all the way round is read in the amelioration mode. The map is read over a whole turn at the own angular spacing of the sensor, and only the part of the map that the sensor could have seen is compared.

The scan has to say what it covers, through `angle_increment` and a ray count. It also has to be centred on the heading of the sensor. A scan that spans more than a turn, or that begins somewhere else, is refused at the point of use rather than answered wrongly.

The odometry mode does not read what a scan covers. It lays every scan out over a whole turn, so it expects a sensor that sees all the way round. It does not refuse a narrower one.

## `size_scan`

`size_scan` decides how many rays a scan is matched at. `0`, the default, matches every ray the scan carries. That is the own resolution of the sensor, with nothing discarded.

In the odometry mode the first scan to arrive settles the size for the session, since two scans can only be matched against each other at one size. A later scan of a different length is resampled to that size rather than dropped. In the amelioration mode the size is settled afresh for every correction, since one correction is never compared against another.

Any other value reduces every scan to that many rays before matching, and refuses a scan that carries fewer. This is the setting to reach for when matching cannot keep up. Execution time rises faster than the ray count does, so halving the rays buys back more than half the time. If a match takes longer than the interval between its inputs, the node says so periodically and names this setting.

## `ray_search`

`ray_search` picks between two ways of finding the wall each ray meets.

`angular` offers each wall only to the rays that can reach it. It returns the nearest wall in front of every ray whatever shape the room is, and its execution time rises in step with `size_scan`.

`windowed` narrows the search for each ray to the neighbourhood of the wall that the previous ray met. It is what this algorithm shipped with, and it is kept so that a run can be compared against results published before `angular` existed. Its execution time rises with the square of `size_scan`. Where a room turns back on itself, it can return a wall standing behind the nearest one.

Measured over 13908 matches drawn from a recorded dataset at `size_scan: 360`, `angular` completes a match in 17.9 ms against 25.4 ms for `windowed`, median. The two disagree on 0.67 per cent of matches, by a median of 3.5 mm. At `size_scan: 1440` the ray casting alone is 3.2 times faster, and at 5760 it is 12.4 times faster.

## `rng_seed`

`rng_seed` decides how the recovery search draws the poses it restarts a match from. `0`, the default, draws them from hardware entropy, as this algorithm has always done. Any other value seeds the generator of each executor thread with that value, once, at the first draw on that thread.

The node runs several executor threads, and any of them may run a match or a correction. So which draw a recovery gets depends on the thread schedule. Two runs over the same input can still differ at a step that needed a recovery, and a correction can settle in one run and be refused in another. On a recording from a real robot, three odometry runs at `rng_seed` 1 went over the same 2000 scans. The second and the third each differed from the first from step 79.

A match that needs no recovery draws nothing, so the seed does not change it.

## The three matcher switches

`enforce_early_gearup`, `enforce_translation_bound` and `recover_on_failed_sift` are carried across from the scan-to-map matcher that this package borrows from. All three are unconditional in that matcher and absent from the odometry one.

The shipped amelioration configuration turns two of them on and leaves `enforce_translation_bound` off. On a recording from a real robot, the bound refused about a quarter of the frames whose estimate was up to 0.25 m out. It also let more wrong answers through than with the bound off.

The shipped odometry configuration leaves all three off. They default to off, since a node given neither configuration file has no mode to infer them from.

With `recover_on_failed_sift` on, a correction reaches the recovery path more often than before. A correction that needs a recovery can differ from one run to the next, as [`rng_seed`](#rng_seed) explains.

## `map_scan_method`

One caster is built per map, not three.

* `ray_marching` walks the true line and is the default.
* `bresenham` walks a lattice approximation of the line. That costs accuracy on a ray that meets a wall at a shallow angle.
* `cddt` precomputes a table. That costs time and memory when a map arrives. It also quantises the cast heading to half a degree, which at thirty metres is about thirteen centimetres of lateral error. That is worse than a five centimetre map.

`map_scan_method` is checked where the map is built rather than at start-up. The three names are recognised in one place, because copying the list into a second place is how the two drift apart.

## The sensor's frame in the amelioration mode

The frame of the sensor used for a correction is read off the scan message rather than from `base_frame_id`, so nothing has to be told twice what the scan already says. `base_frame_id` keeps meaning the sensor everywhere.

`robot_frame_id` is looked up against the frame of the scan, because an incoming estimate places the robot and the matcher needs to know where the sensor sits on it. The whole rotation is read, not its heading alone, so a sensor mounted upside down needs nothing set.
