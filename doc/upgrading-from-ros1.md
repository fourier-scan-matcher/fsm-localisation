# Upgrading from the ROS 1 version

This page concerns the odometry mode, which is the part that has a ROS 1 predecessor. It lists what changed between the two versions and the defects that were corrected on the way.

## The matcher is unchanged

This is measured rather than asserted. Driven over identical synthetic scans, the two versions agree on every published quantity to better than 4e-15. That is six orders of magnitude inside the 1e-9 bar that the comparison demands. Both sides are checked against themselves first, three runs each, so that the comparison rests on something reproducible.

## It is faster

Driven over the same synthetic scans on the same machine, compiled with the same optimisation settings and with the ROS layer taken out of the picture on both sides, a match takes a little under half the time it did. The median over 3444 matches across six scenarios is 18.3 ms against 45.6 ms. Roughly half of that gain comes from a compiler fifteen years newer and from returning results rather than writing them through output pointers. The rest comes from the new `angular` ray search.

## What changed

* The four services return `std_srvs/srv/Trigger` instead of taking and returning nothing, so callers now get a success flag and a message.
* Output is stamped from the incoming scan rather than from the clock at the moment of processing. The reported twist follows from the interval between scan stamps, so it no longer varies with machine load.
* `std_msgs/Header` has no sequence number in ROS 2, so the published messages no longer carry one.
* The reliability and the depth of the scan subscription are parameters. The default mirrors ROS 1, but a `best_effort` sensor driver now needs `scan_qos_reliability` set to match, or no scans arrive at all.
* Frame id defaults lost their leading slash.
* A scan carrying fewer ranges than `size_scan` is refused with a warning instead of being read past its end.

## Defects corrected before the port

Eight defects were corrected before the port. The numbers above are measured against a ROS 1 build carrying those corrections rather than against the published one. Output from this version therefore differs from the published ROS 1 version by more than the figures above.

* The rotation matrix that accumulates the trajectory mixed single and double precision, so it was not a rotation. Its determinant was 1.7e-8 away from unity, and since it is composed once per scan the error grew along the whole path.
* The initial pose supplied through `set_initial_pose` was built in single precision, which degraded it to about seven significant figures.
* The convergence criterion of the translation stage took a single precision square root of a double.
* Gap filling read one element before the start of an empty list whenever a scan contained no invalid returns at all, which crashed the node. Real sensors nearly always return at least one bad ray, which is why this survived so long.
* With `pose_estimate_topic` unset, the fallback was written to the wrong field. The pose publisher was given an empty topic name and the node threw during construction, so it could not start at all without that parameter.
* Frame id fallbacks carried a leading slash, which tf2 rejects.
* Two assertions checked that an unsigned value was at least zero.
* Output was stamped from the wall clock rather than from the scan.

## Defects corrected in the core of this package

Two more defects were found and corrected in the core of this package. One was an out of bounds read in the rotation stage. The other was a read of an empty vector reachable through `recover_on_failed_sift`. The first changes the rotation criterion that the odometry path reports. The recorded scenarios could not have caught it, because they compare poses.

Known gaps and deliberate omissions are recorded in [FOLLOWUP.md](../FOLLOWUP.md).
