# Performance

This page describes what the map costs and what it bounds in the amelioration mode. The measurements were taken on a 1.70 GHz laptop core. [`ray_search`](parameters.md#ray_search) gives the timings of the two ray searches, [Keyframes](parameters.md#keyframes) gives the match times of the odometry mode with and without keyframes, and [Upgrading from the ROS 1 version](upgrading-from-ros1.md) compares the speed of this version with the ROS 1 version.

## A correction is cheaper than an odometry match

The comparison below used the same room, the same scan, the same settings and the same starting estimate. Only the reference changed.

| Reference | One whole match | Against the ring |
| --- | --- | --- |
| the previous scan, as a ring of points | 24.3 ms | |
| a map at 0.05 m a cell | 16.0 ms | 0.66 times |
| a map at 0.20 m a cell | 19.2 ms | 0.79 times |

One cast alone is cheaper still, between two and a half and three and a half times, at every ray count from 180 to 5760. A ray marched through a distance transform takes a handful of steps across open space. A ray offered to a ring of points must be resolved against a wall list whose length is the ray count.

The cost also barely moves between the two resolutions, which are sixteen times apart in cell count, because marching takes steps proportional to distance rather than to cells. A finer map is not a slower one.

## The cell size bounds the accuracy

What the map costs is accuracy. The comparison below recovered a pose whose truth is known, with the same setup as above.

| Reference | Position error |
| --- | --- |
| the previous scan, as a ring of points | 0.41 mm |
| a map at 0.05 m a cell | 3.19 mm |
| a map at 0.20 m a cell | 13.77 mm |

The error is about a fifteenth of a cell at both resolutions. The ring of points carries the room to full double precision, and the map carries the room to the nearest cell. So the resolution of the map sets the floor under the accuracy of a correction. Choose the resolution accordingly. This is the trade, and it is not the execution time.
