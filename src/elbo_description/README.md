# Elbo robot description

This package defines the Elbo robot: a 6-axis arm with a parallel-jaw gripper and a gripper camera.
It provides motor calibration and RViz launch files.

## Joints, frames, and conventions

| Servo ID | Joint | Axis at the zero pose | Positive direction |
| --- | --- | --- | --- |
| 1 | `joint_1` | Vertical (yaw) | Base turns counterclockwise seen from above |
| 2 | `joint_2` | Pitch | Upper arm tilts forward |
| 3 | `joint_3` | Pitch | Forearm pitches down |
| 4 | `joint_4` | Roll along the forearm | Counterclockwise, seen from behind the robot |
| 5 | `joint_5` | Pitch | Gripper pitches down |
| 6 | `joint_6` | Roll along the gripper | Counterclockwise, seen from behind the robot |
| 7 | `gripper` | Gripper gear | Jaws close; 0 rad is open |

The **zero pose** (all joints at 0 rad) is an L shape:

- The upper arm is vertical.
- The forearm and gripper are horizontal and point forward.
- The jaws open sideways.
- The camera is on top.

![Elbo model in the home (zero) pose and the ready pose](../../docs/images/elbo-poses.png)
*Model render: `home` (left) and `ready` (right).*

`base_link` follows REP 103.
+X points forward toward the gripper at the zero pose, and +Z points up.
Its origin is on the table plane, under the `joint_1` axis.
The CAD base frame is the fixed child `base`.

`gripper_frame_link` and `tool0` sit between the jaw tips.
+Z is the approach direction and +Y points to the camera side.
This matches the `so_arm101_pgripper` workspace, so Servo tool-frame commands behave the same on both arms.

The two jaw joints are prismatic mimics of the `gripper` motor.

> [!NOTE]
> At the zero pose, `joint_4` and `joint_6` are collinear.
> This is a wrist singularity, so the SRDF also defines a `ready` pose for Servo.

## Build and inspect the model

From the workspace root, run:

```bash
pixi install
pixi run build
pixi run test
pixi run check
pixi run display
```

`pixi run display` starts the model with joint sliders.
It does not open a motor serial port.
Use it during calibration to see each joint's positive direction.

## Calibrate the physical arm

> [!WARNING]
> Support the arm throughout calibration. With torque disabled it falls under its own weight.
> Calibration rewrites motor EEPROM.

LeRobot does not support Elbo.
The calibration script uses LeRobot's generic serial motor bus (`SerialMotorsBus`, LeRobot 0.7.1) directly.

### Identify the serial device

Find the current port:

```bash
pixi run lerobot-find-port
```

Ping servo 1 on that port:

```bash
pixi run ./install/feetech_ros2_driver/bin/demo ping /dev/ttyACM0
```

Continue only after `Ping success`.
Repeat for IDs 2–7 to confirm all seven motors respond.
If ID 8 also responds, this is an ElRobot, not an Elbo.
To change motor IDs, read [Set the motor IDs](../../README.md#set-the-motor-ids).

### Run full calibration

```bash
pixi run calibrate --port /dev/ttyACM0 --robot-id elbo --calibration-dir config/hardware
```

1. Type `WRITE_EEPROM` to start.
2. The script checks that exactly motor IDs 1–7 answer and that no motor reports an alarm
   (low voltage, overheating, overload), and stops without writing anything if not.
   It saves the values the motors hold to `<id>.<time>.servo-before.json`, then disables torque on all seven motors.
3. For each motor in turn, from `joint_1` to `gripper`, it prints the positive direction.
   - Move the joint slowly to its **positive** physical stop and press Enter.
   - Move it through its whole travel to the **negative** stop and press Enter.
   - For the gripper, close the jaws fully first, then open them fully.
4. The script shows the result for that motor. Accept it with Enter, or type `r` to repeat it.
5. At the end, type `WRITE_CALIBRATION` to write EEPROM and the configuration files.

The live tick display updates while you move a joint.
The script follows the position continuously, so travel can cross the encoder's 4095→0 boundary.

The script sets each homing offset so the middle of the measured travel reads tick 2048.
Increasing ticks can mean a positive or a negative angle.
The script records this as `direction`.
Limits keep a 34-tick (about 3°) margin from each stop.
They also never pass the model limits, even if a joint can be pushed further by hand.
Beyond about -90° on `joint_2` and 94° on `joint_3`, the parts collide.

If you cancel, press Ctrl-C, or an error occurs before the final write, the script writes the previous values back,
reads them back, and says whether every joint holds them.

### If a calibration run fails

Before its first write, the script saves the values the motors hold to `<id>.<time>.servo-before.json`
next to the record. It names that file at the end of every run.

- `Previous calibration restored and verified` means every joint holds its values from before the run again.
- `RESTORE FAILED: <joint> holds …, should hold …` means that joint did not take its old values back.
- `RESTORE NOT VERIFIED: <joint> did not answer` means the script could not read that joint back.
  A joint the run had written to may hold homing offset 0 and EEPROM limits 0..4095 (the values used while it is measured),
  or its new values if the final write had started.
- `RESTORE INTERRUPTED` means the restore stopped partway; `--check` tells what each joint holds.

A run that ends with `RESTORE FAILED`, `RESTORE NOT VERIFIED` or `RESTORE INTERRUPTED` exits with code 4,
whatever stopped the run. Code 2 still means a cancelled run that left the servos as they were.

After a failure, fix the cause (cable, power supply), then run `--check` (below) before anything else.
Recalibrate the joints it reports with `--joint`, or run a full calibration if there is no record yet.
The servo-before file holds the old homing offset and limits of every motor, if you need them.

### How the zero is chosen

By default (`--zero-method stops`), the script centres the measured travel on the expected stops.
For `joint_2` and `joint_3`, these are the angles where the CAD parts touch.
The other joints use the limits of the original NormaCore design.
The script warns if a measured travel differs from the CAD travel by more than 15°.

With `--zero-method pose`, the script asks you to hold each arm joint at its zero pose after the two stops.
Use this method if the read-only check shows a zero error.
A level and the `display` model help to find the zero pose.

The gripper is anchored at its closed stop, like the SO-ARM101 workspace.
0 rad is 2.2028 rad of travel away from the closed stop.
If the gripper has less travel, the script warns you.
In that case, lower the SRDF `close` state to the new upper limit.

### Recalibrate one motor

To repeat one or more motors and keep the rest of an existing calibration, run:

```bash
pixi run calibrate --port /dev/ttyACM0 --robot-id elbo \
  --calibration-dir config/hardware --joint joint_5 --zero-method pose
```

`--joint` is repeatable.

### Check a stored calibration without writing

```bash
pixi run calibrate --port /dev/ttyACM0 --robot-id elbo --calibration-dir config/hardware --check
```

The script runs the same motor ID check, reads the calibration stored in each motor, its status, voltage and present position,
and compares the calibration with `<id>.json`.
It prints one line per motor.
It exits with 0 if every motor matches and reports no alarm, 1 on a mismatch or an alarm,
and 3, with a one-line reason, if it could not check the arm (no record, port not found, another arm, no answer).
It asks for no confirmation, writes nothing to the motors or the files, and leaves torque as it was.

### Calibration files

| File | Purpose |
| --- | --- |
| `<id>.json` | Calibration record: EEPROM values, zero tick, direction, and limits |
| `<id>.state.yaml` | Read-only ROS mapping without EEPROM fields |
| `<id>.control.yaml` | Motion configuration with EEPROM and PID fields |
| `<id>.joint_limits.yaml` | Calibrated URDF joint limits |
| `<id>.<time>.stops.json` | Raw unwrapped stop measurements |
| `<id>.<time>.previous.json` | Previous calibration record, when present |
| `<id>.<time>.servo-before.json` | The values the motors held before a calibration run, saved before its first write |

The motion configuration uses norma-core's ElRobot PID preset: P 16, I 0, D 0.
The gripper also gets a 250 protection current, as on the SO-ARM101.

## Physical check 1: read-only RViz

Do not run the calibration script and the ROS driver at the same time.
Both require exclusive access to the serial bus.

```bash
pixi run real-rviz
```

1. Support the arm.
2. Move each joint by hand.
3. Make sure that RViz follows in the same direction.
4. Put the arm in the zero pose. Make sure that every arm joint shows about 0 rad.
   To see the angles, run `pixi run bash -c 'source install/setup.bash && ros2 topic echo /joint_states'` in a second terminal.
5. Open the gripper. Make sure that `gripper` shows about 0 rad.
6. Close the gripper by hand. Make sure that the angle increases.

If a joint moves the wrong way, recalibrate it with `--joint`.
At its positive prompt, the joint was probably moved toward its negative stop.

If a zero is visibly off, recalibrate that joint with `--zero-method pose`.

If a joint wraps, times out, or the wrong joint responds, stop and check the wiring and servo IDs.

## Physical check 2: motor motion

> [!WARNING]
> Complete the read-only check before motor motion.
> Support the arm. Keep the power connector accessible.

```bash
source install/setup.bash
ros2 launch elbo_description real.launch.py \
  port:=/dev/ttyACM0 \
  joint_config_file:=$PWD/config/hardware/elbo.control.yaml \
  joint_limits_file:=$PWD/config/hardware/elbo.joint_limits.yaml \
  read_only:=false \
  confirm_hardware:=MOVE_REAL_ARM
```

This starts the `/arm_controller/follow_joint_trajectory` interface.
Hold the arm near the `ready` pose, with every joint at least 5° from its stops, before you start.
The driver reads every position and aims each motor at the place where it already is, then enables torque.
If a joint is outside its limits or a position cannot be read, the motors stay off and the terminal shows `Elbo stays off`.

Begin with small, low-speed, single-joint goals inside the calibrated limits.

## Model sources

`cad/Elbo.sc` is the source of the link frames, masses, inertias and meshes.
`urdf/elbo.sim.urdf` is generated from the xacro files by `pixi run export-sim`. Do not edit it by hand.

The camera body is part of the `gripper_carriage` mesh.
`camera_link` and `camera_optical_frame` are at the lens of the CAD camera, which tilts 25° toward the jaws.

See [ATTRIBUTION.md](ATTRIBUTION.md) for the NormaCore sources, the changes and the licenses.
