# Background

This page explains how FSM matches scans and why it is robust, and how the amelioration mode reads the map. The theory and the experimental performance of FSM are presented in the IROS 2022 article that [Citation](../README.md#citation) in the README gives.

## Matching without correspondences

Both modes match scans _without establishing correspondences_ between elements of the input scans or their properties. Instead they leverage the periodicity of the range signal, so FSM may exploit properties of the Discrete Fourier Transform. These two pillars support the robustness of the pose error of FSM against sensor noise and against the distance between consecutive poses. The figure below summarises the key experiments.

![Experimental results at a glance](https://i.imgur.com/GvFlHgF.png)

## How the amelioration mode reads the map

**The matcher casts into the map at every pose it tries.** The map is the reference the matcher works against, throughout rotation and translation, rather than a scan frozen at the pose the correction started from.

This is where the package departs from [cbgl](https://github.com/cbgl/cbgl), which the ray casting is borrowed from. cbgl manufactures one scan at the starting estimate and matches against that ring of points. A ring taken at one pose is only an approximation of the map. It is correct where it was taken and less so at every pose the matcher then walks to. Casting into the grid itself removes that approximation. What comes back is a corrected pose rather than a displacement.

## One minute summary video

[![1 min summary video](http://img.youtube.com/vi/hB4qsHCEXGI/0.jpg)](http://www.youtube.com/watch?v=hB4qsHCEXGI "1 min summary video")
