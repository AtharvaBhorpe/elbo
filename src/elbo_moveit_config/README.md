# Elbo MoveIt and Servo

This package provides MoveIt 2 and Servo launches for mock and real hardware.

The `arm` planning group contains six arm joints, `joint_1` to `joint_6`.
The `gripper` motor forms a separate one-joint group.
The two jaw joints mimic the gripper motor.
MoveIt does not command the jaw joints directly.

## Start mock MoveIt

From the workspace root, run:

```bash
pixi install
pixi run build
pixi run moveit-demo
```

The demo uses `mock_components/GenericSystem`.
It does not open a serial port or enable motor torque.
The mock arm starts in the `ready` pose.

## Plan in RViz

1. Select the `arm` group in the MotionPlanning panel.
2. Set the start state to the current state.
3. Keep approximate IK active.
4. Move the tool marker to a reachable pose, or choose the `home` or `ready` goal state.
5. Select **Plan**.
6. Examine the path.
7. Select **Execute**.

For gripper motion, select the `gripper` group.
Choose the `open` or `close` named state.

## Named states

| State | Group | Meaning |
| --- | --- | --- |
| `home` | `arm` | All joints at 0 rad: upper arm vertical, forearm and gripper horizontal |
| `ready` | `arm` | Gripper about 22 cm in front and 11 cm above the table, pointing down and forward |
| `open` | `gripper` | 0 rad |
| `close` | `gripper` | 2.2028 rad |

`home` is a wrist singularity: `joint_4` and `joint_6` are collinear when `joint_5` is 0.
MoveGroup can plan to and from it.
Servo cannot move the tool in Cartesian mode there, so start Servo from `ready`.

## IK

The arm has six degrees of freedom: exactly what a full 6-D pose needs.
Most targets therefore have only a few solutions, and some have none.
The `pick_ik` solver weighs position and orientation equally.
It runs in local mode and prefers the solution closest to the current joints.
It can report no solution for a target outside the workspace.

## Collision exclusions

The SRDF disables collision checks only for these link pairs:

- Parent and child links (Adjacent)
- The gear and the two jaws, which touch by design (Default).

The joint limits prevent collisions between parent and child links.
All other link pairs remain checked, including the gripper against the base.

## Real MoveIt

> [!WARNING]
> Complete the read-only robot checks before this task.
> Support the arm. Keep the power connector accessible.
> This task enables torque on all seven motors.

Run:

```bash
pixi run moveit-real
```

Hold the arm near the `ready` pose, with every joint at least 5° from its stops, before you start.
If a joint is outside its limits, the motors stay off and the terminal shows `Elbo stays off` and the joint name.
If a joint later rests outside its limits, MoveIt reports `Start state out of bounds` and the controller stops accepting motion.
Stop the task, move the joint inside by hand, and start again.

The launch starts the real controllers, MoveGroup, Pick IK, and RViz.
It uses the calibrated motor configuration and joint limits.

1. Set velocity and acceleration scales to `0.05`.
2. Plan to `ready` first.
3. Examine the path.
4. Execute only a small reachable motion.

If the arm jumps, vibrates, buzzes, or moves in the wrong direction, stop the launch immediately.

## Mock Servo

Servo controls the six arm joints.
The gripper remains a separate actuator.

In terminal 1, start Servo and RViz:

```bash
pixi run moveit-servo-demo
```

Wait for `Servo initialized successfully`.
Choose one input process in terminal 2.

### Keyboard input

```bash
pixi run servo-keyboard-input
```

Focus the input terminal before pressing control keys.
Do not press Enter after a control key.

The combined `pixi run moveit-servo-keyboard` task is also available.

### PS4 input

```bash
pixi run servo-ps4-input
```

The combined `pixi run moveit-servo-ps4` task is also available.

## Real Servo

> [!WARNING]
> Complete the read-only robot checks before this task.
> Support the arm. Keep the power connector accessible.
> This task enables torque on the arm and gripper motors.

In terminal 1, run:

```bash
pixi run moveit-servo-real
```

The task uses the calibration for `elbo` on `/dev/ttyACM0`.
If Linux assigns another port, update the task in `pixi.toml`.

Before Cartesian commands, move the arm to `ready`.
Use joint mode, or plan to `ready` in RViz from the real MoveIt launch.

When Servo reports that it is ready, start `servo-keyboard-input` or `servo-ps4-input` in another terminal.
Start with small single-joint motions.

## Keyboard controls

The keyboard starts in Cartesian mode.

| Keys | Action |
| --- | --- |
| `w/s`, `a/d`, `r/f` | Linear X, Y, and Z motion |
| `u/o`, `i/k`, `j/l` | Roll, pitch, and yaw motion |
| `m` | Switch between Cartesian and joint modes |
| `1`–`6` | Positive motion of `joint_1`–`joint_6` in joint mode |
| `q w e r t y` | Negative motion of `joint_1`–`joint_6` in joint mode |
| `g` | Toggle the gripper |
| `c` | Switch between `base_link` and `gripper_frame_link` |
| Space | Send a zero command |
| `x` | Exit keyboard input |

In `base_link`, X is forward, Y is left, and Z is up.

## PS4 controls

Hold `L1` as the deadman control.

| Input | Cartesian mode | Joint mode (`R1` with `L1`) |
| --- | --- | --- |
| Left stick horizontal | Linear Y | `joint_1` |
| Left stick vertical | Linear X | `joint_2` |
| Right stick horizontal | Angular Y | `joint_5` |
| Right stick vertical | Angular X | `joint_3` |
| Direction pad horizontal | Angular Z | `joint_4` |
| Triggers | Linear Z | `joint_6` |

| Input | Action |
| --- | --- |
| Triangle | Change the command frame |
| Cross with `L1` | Toggle the gripper |

The Linux `joy` axis order can differ between controller drivers.
Before real-arm use, examine `/joy` and the axis configuration.

## Servo limits

Servo uses the stock MoveIt 2.12 package.
It has its own IK solver, KDL, in `servo_kinematics.yaml`.
Do not give Servo the Pick IK settings: Pick IK accepts any pose within 5 mm,
so it answers each Servo step of about 1 mm with "do not move".

Jacobian condition numbers mix metres and radians, so a small arm has large values.
Across the Elbo workspace, the median is about 81; `ready` is about 26.
Singularity scaling starts at `80` and stops motion at `160`.

## Configuration files

| File | Purpose |
| --- | --- |
| `elbo.srdf` | Planning groups, named states, and collision exclusions |
| `elbo.urdf.xacro` | Description with a `world` link, for MoveIt |
| `kinematics.yaml` | Pick IK configuration for planning |
| `servo_kinematics.yaml` | KDL configuration for Servo |
| `ompl_planning.yaml` | OMPL planning configuration |
| `moveit_controllers.yaml` | MoveIt trajectory-controller mappings |
| `ros2_controllers.yaml` | Controller configuration |
| `joint_limits.yaml` | MoveIt velocity and acceleration limits |
| `servo.yaml` | Servo configuration |
| `ps4.yaml` | PS4 axis and button mapping |
