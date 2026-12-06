# Why a correction is refused

This page lists every reason for a refused correction in the amelioration mode. [Troubleshooting](../README.md#troubleshooting) in the README covers the most common ones and what to check for each.

Every refusal is returned as a sentence.

## Refused by the node

Before it matches, the node refuses a correction for these reasons:

* the node holds no map, or no scan, yet
* the scan spans more than a whole turn, or is not centred on the heading of the sensor, or its first angle is not a number
* the estimate names a frame other than the frame of the map
* the position of the estimate is not finite, or its orientation carries no heading
* the estimate is stamped before zero
* the placement of the sensor on the robot cannot be read from the transform tree, or carries no heading

## Refused by the matcher

The matcher then refuses for six reasons:

* the scan is too short to match
* the scan carries no usable range
* the aperture of the scan is not something a sensor can cover
* the estimate is not on free space, which covers both a position outside the map and one on a blocked cell
* every ray cast from the estimate came back at maximum range, so the estimate sees nothing of the map
* the match spent its whole recovery budget without settling

The last reason is deliberately conservative. A match that needed every recovery it was allowed is refused even where the last attempt happened to converge, because from outside the matcher those two cases cannot be told apart.

## Unknown cells

A cell that no sensor has ever seen blocks a ray, whatever `occupancy_threshold` is set to. The matcher may not walk into territory that the map says nothing about.
