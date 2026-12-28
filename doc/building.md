# Building

This page describes the Docker image, the two build options for comparing builds, how to use this package as a dependency of your own package, and the build that traces where the time goes. [Installation](../README.md#installation) in the README gives the normal build.

## The Docker image

The first step of the build upgrades the packages of the base image. The image thus gets the current ROS packages, also when the base image on your machine is old. [Faults of two ROS libraries](troubleshooting.md#faults-of-two-ros-libraries) describes two faults that older ROS packages have.

## Build options for comparing builds

Two build arguments change the arithmetic. Both default to off, which is what this package ships as.

```bash
docker compose -f docker/docker-compose.yml build \
  --build-arg EXACT_FP=ON --build-arg DETERMINISTIC_FFT=ON
```

`EXACT_FP=ON` forbids the compiler from reassociating floating point arithmetic, so two compilers give comparable numbers. `DETERMINISTIC_FFT=ON` makes FFTW pick its plan by heuristic rather than by timing itself, so two runs of one binary give the same numbers. Both cost speed. Turn them on to compare builds, not to run a robot.

**Whoever builds this package settles the arithmetic for everything above it.** The choice is recorded where a dependent package reads it, so a package built against this one follows it rather than making its own. The next section shows how.

## As a dependency of your own package

The matcher is usable without the node. Name this package in your manifest and link the target you want. `fsm_localisation::fsm_localisation_core` is the matcher on its own and pulls in no ROS. `fsm_localisation::fsm_localisation_interface` is the class of the node.

```cmake
find_package(fsm_localisation REQUIRED)

target_link_libraries(your_target fsm_localisation::fsm_localisation_core)
```

Each target carries the headers of this package and its own dependencies, so Eigen, CGAL and FFTW3 do not have to be found again on your side.

One thing to know before trusting the numbers. Nearly all of the matcher is in the header, so your own compiler flags govern the arithmetic of what you call, not the flags this package was built with. That is a hazard rather than a freedom. Two sets of flags over one header put two definitions of one inline function into a single process, and which one survives linking is the choice of the linker rather than anybody's intention.

So this package records what it was built with, and a dependent package should follow it rather than choose again:

```cmake
find_package(fsm_localisation REQUIRED)
add_compile_options(${FSM_LOCALISATION_BUILT_COMPILE_OPTIONS})
```

`FSM_LOCALISATION_BUILT_EXACT_FP` is set beside it, true or false, for anything that wants to report the choice rather than follow it. The transform planning choice needs neither. It travels as a compile definition on the exported library targets and reaches your translation units through the link.

The figures quoted in this documentation were measured at the settings that the `CMakeLists.txt` of this package sets. The tolerance you can hold it to at other settings has not been characterised.

## Diagnostics

The matching core reports in plain strings and does not write to a terminal itself. It hands each line to whatever destination the host installed, through `fsm_localisation::setDiagnosticSink`, and drops the line where nothing was installed. The node installs a destination that forwards to `RCLCPP_INFO`, so anything the core says arrives in the ordinary ROS log.

In an ordinary build there is almost nothing to say. The stage timings, which are the bulk of it, are compiled out unless the core is built with `FSM_LOCALISATION_TRACE`:

```sh
colcon build --cmake-args "-DCMAKE_CXX_FLAGS=-DFSM_LOCALISATION_TRACE"
```

That build is for finding out where the time goes and is not the one to run a robot with, because it reads the clock around every stage of every iteration.
