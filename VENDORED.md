# External source pins

The workspace pins external source packages as Git submodules.
Workspace-specific build configuration stays outside those directories.

| Package | Repository | Version | Commit |
| --- | --- | --- | --- |
| `pick_ik` | <https://github.com/PickNikRobotics/pick_ik> | `1.1.1` | `f47bd8fbfa3c78d4236131a0577d9ec7346f77a9` |
| `feetech_ros2_driver` | <https://github.com/ros-physical-ai/feetech_ros2_driver> | `0.2.2` | `18aed7fb26d3e2b4c0b47762f39d8698b7032422` |

These are the same pins as the `so_arm101_pgripper` workspace.

To add the submodules to a fresh copy, run:

```bash
./setup_sources.sh
```

For a clone that already records them, run:

```bash
git submodule update --init --recursive
```

## Build integration

`colcon.meta` disables the upstream Pick IK test build.
This prevents its configure-time Catch2 download without changes to Pick IK.

`elbo_hardware` reuses the Feetech protocol library and YAML helpers.
It implements the per-joint `center_tick` and `direction` mapping and the raw-current state interface.

The upstream Feetech package does not install its core headers.
The local plugin reads those headers from the sibling submodule.

## MoveIt Servo

This workspace uses the stock `ros-jazzy-moveit-servo` 2.12.4 package.
The SO-ARM101 workspace pins a Servo fork that fixes the thin-SVD indexing for a 6-by-5 Jacobian.
The Elbo arm group has six joints, so its Jacobian is square (6-by-6) and does not use that code path.

## Source notices

Upstream source packages retain their licenses and notices.
The [model attribution](src/elbo_description/ATTRIBUTION.md)
records the robot-description sources separately.
