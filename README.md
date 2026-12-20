# Elbo

Elbo is a 3D-printed robot arm with six joints, a parallel-jaw gripper and a gripper camera.
It is a redesign of the [NormaCore ElRobot](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot):
one motor is removed and the upper arm is one longer link.

| | |
| --- | --- |
| Joints | 6, plus the gripper |
| Motors | 7 Feetech ST3215 (12 V), IDs 1–7 |
| Reach | 416 mm from the shoulder axis to the jaw tips |
| Mass | 0.94 kg with motors |
| Printed parts that differ from ElRobot | 4 |

Reach and mass are computed from the robot model, not measured on the arm.

- **Build one:** [printable parts, bought parts and assembly](hardware/README.md)
- **Teleoperate and record with LeRobot:** [elbo_lerobot](https://github.com/AtharvaBhorpe/elbo_lerobot)

This ROS 2 Jazzy workspace provides:

- Six arm joints and one gripper motor (Feetech ST3215, IDs 1–7)
- Motor calibration and read-only RViz
- Mock and real MoveIt 2 planning with Pick IK
- MoveIt Servo with keyboard or PS4 input
- A model that MuJoCo can load directly
- Gripper and external webcam capture with separate lens calibrations.

![The Elbo leader (black) and follower (orange)](docs/images/elbo-leader-and-follower-pose.webp)
*The leader (front) and the follower (back), both built with the blue long upper arm.*

![Assembly animation of the Elbo follower](docs/images/elbo-assembly.gif)

![Elbo model in the home and ready poses](docs/images/elbo-poses.png)
*Model render: `home` (all joints at 0 rad) and the `ready` Servo start pose.*

> [!IMPORTANT]
> Run on the real arms so far: motor calibration here (with LeRobot 0.6.1), and teleoperation, recording and
> replay through [elbo_lerobot](https://github.com/AtharvaBhorpe/elbo_lerobot).
> The calibrator now runs on LeRobot 0.7.1 and has been tested only against simulated motors:
> run `pixi run calibrate ... --check` on the arm before a calibration that writes.
> On a new build, treat the first calibration and the read-only check as validation steps.

> [!WARNING]
> Start with a mock task. Real tasks can enable torque and move the arm.

## Install and build

Install Pixi on Linux x86_64.

From the workspace root, get the pinned source packages (Git submodules):

```bash
./setup_sources.sh
```

You can skip this step if you cloned with `git clone --recurse-submodules`.

Install the dependencies:

```bash
pixi install
```

Build and run the workspace tests:

```bash
pixi run build
pixi run test
```

The camera launch also requires system `v4l-utils`:

```bash
sudo apt install v4l-utils
```

## Start the mock robot

Start the robot model with joint sliders:

```bash
pixi run display
```

For mock planning, start MoveIt:

```bash
pixi run moveit-demo
```

Mock tasks do not open a motor serial port or enable torque.

In RViz:

1. Select the `arm` planning group.
2. Keep **Approx IK Solutions** active.
3. Move the tool marker to a reachable pose, or pick the `home` or `ready` goal state.
4. Select **Plan**.
5. Examine the planned path.
6. Select **Execute**.

For gripper motion, select the `gripper` group.
Choose the `open` or `close` named state.

Six joints are just enough to reach a full position and direction,
so some targets near the edge of the workspace have no solution.

## Use the real robot

> [!WARNING]
> Support the arm. Keep the power connector accessible.
> Real motion tasks enable motor torque.
> If the arm moves unexpectedly, vibrates, or buzzes, stop the task.

### Connect only one arm

Elbo and an ElRobot can both appear as `/dev/ttyACM0`, and their motor IDs mean different joints.

- **Unplug every other arm before you start a real task.** The motion tasks cannot tell which arm is connected.
- Calibration stops if it finds a motor ID above 7.
- The real tasks refuse calibration files from another arm.

### Set the motor IDs

Skip this step if the motors already have the IDs in the last column.

| Joint | ElRobot ID | Elbo ID |
| --- | --- | --- |
| `joint_1` | 1 | 1 |
| `joint_2` | 2 | 2 |
| `joint_3` | 4 | 3 |
| `joint_4` | 5 | 4 |
| `joint_5` | 6 | 5 |
| `joint_6` | 7 | 6 |
| `gripper` | 8 | 7 |

The original motor 3 is not used.

Connect **one motor only** to the bus, then set its new ID.
This example sets ID 3:

```bash
pixi run python -c "
from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus
bus = SerialMotorsBus('/dev/ttyACM0', {'motor': Motor(3, 'sts3215', MotorNormMode.RANGE_M100_100)})
bus.setup_motor('motor')
bus.disconnect(disable_torque=False)"
```

Repeat for each motor. With several motors connected, the command changes whichever one it finds first.

### Calibrate the motors

LeRobot has no Elbo class.
This workspace has its own calibration script on LeRobot 0.7.1's serial motor bus.

```bash
pixi run calibrate --port /dev/ttyACM0 \
  --robot-id elbo \
  --calibration-dir config/hardware
```

For each motor, you move the joint by hand to its positive stop and then to its negative stop.
The script derives the zero, direction, and limits, and writes them to EEPROM and `config/hardware`.

To compare the calibration stored in the motors with `config/hardware/elbo.json` without writing anything,
add `--check` to the same command. It exits with 0 when every motor matches and no motor reports an alarm.

Read the [description guide](src/elbo_description/README.md#calibrate-the-physical-arm)
for the positive directions, the zero methods, and single-joint recalibration.

### Read-only RViz

Run the read-only task before real motion:

```bash
pixi run real-rviz
```

The driver reads physical joint states without enabling torque.
To see the angles in radians, run this in a second terminal:

```bash
pixi run bash -c 'source install/setup.bash && ros2 topic echo /joint_states'
```

1. Move each joint by hand.
2. Make sure that RViz follows in the same direction.
3. Put the arm in the zero pose: upper arm vertical, forearm and gripper horizontal and forward.
4. Make sure that every arm joint shows about 0 rad.
5. Open the gripper and make sure that `gripper` shows about 0 rad.

### MoveIt planning

If read-only RViz matches the physical arm, hold it near the `ready` pose with every joint at least 5° from its stops, then run:

```bash
pixi run moveit-real
```

The motors stay off if a joint is outside its limits or a position cannot be read.
The terminal then shows `Elbo stays off` and names the joint. Stop the task, move that joint inside its limits by hand, and start again.

Use **Plan** before execution.
Start with a small motion and low velocity and acceleration scales.

### MoveIt Servo

In terminal 1, start the real Servo task:

```bash
pixi run moveit-servo-real
```

Move the arm to the `ready` pose before Cartesian commands.
The `home` pose is a wrist singularity.

When Servo reports that it is ready, start keyboard input in terminal 2:

```bash
pixi run servo-keyboard-input
```

Start with small single-joint motions.
Press Space to send a zero command.
Press `x` to exit the keyboard input.

The real tasks use `/dev/ttyACM0` by default.
Make sure that this device belongs to Elbo, not to another arm.
If the device path changes, update the task in [pixi.toml](pixi.toml).

Read the [MoveIt and Servo guide](src/elbo_moveit_config/README.md)
for input maps and operating limits.

## Cameras

The lens calibrations belong to the cameras, not to the arm.
They stay valid when you move the same cameras to Elbo.

```bash
pixi run gripper-cam
pixi run external-cam
```

Read the [camera guide](src/elbo_cameras/README.md) for device selection and calibration.

## Commands

| Command | Purpose | Motor action |
| --- | --- | --- |
| `pixi run build` | Build the workspace | Does not control physical motors |
| `pixi run test` | Run workspace tests | Does not control physical motors |
| `pixi run check` | Examine the generated URDF | Does not control physical motors |
| `pixi run export-sim` | Update the MuJoCo model after an xacro change | Does not control physical motors |
| `pixi run display` | Show the model with joint sliders | Does not control physical motors |
| `pixi run moveit-demo` | Start mock MoveIt | Does not control physical motors |
| `pixi run moveit-servo-demo` | Start mock Servo | Does not control physical motors |
| `pixi run real-rviz` | Read physical joint states | Does not enable torque |
| `pixi run moveit-real` | Plan and execute real motion | Enables torque |
| `pixi run moveit-servo-real` | Start real Servo | Enables torque |
| `pixi run calibrate ...` | Calibrate the motors | Disables torque during calibration |
| `pixi run gripper-cam` | Start calibrated raw capture | Does not control physical motors |
| `pixi run external-cam` | Start the calibrated external webcam | Does not control physical motors |

## Simulation

MuJoCo loads [`elbo.sim.urdf`](src/elbo_description/urdf/elbo.sim.urdf) directly:

```python
model = mujoco.MjModel.from_xml_path("src/elbo_description/urdf/elbo.sim.urdf")
```

The file is generated from the ROS model, so both always have the same joints, masses and frames.
After you edit an xacro file, run `pixi run export-sim`.

## Change the gripper

The gripper has its own file, [`elbo_gripper_macro.xacro`](src/elbo_description/urdf/elbo_gripper_macro.xacro).
A replacement must provide:

- The link `gripper_carriage`, which `joint_6` carries
- The motor joint `gripper`, where 0 rad is open and positive angles close
- The frames `gripper_frame_link`, `tool0`, `camera_link` and `camera_optical_frame`.

Update the gripper travel in `canonical_joint_limits.yaml`, `calibration.py`, the SRDF and the two Servo
input programs, and the jaw links in the SRDF. Then run `pixi run export-sim` and `pixi run test`.

## Workspace layout

| Path | Purpose |
| --- | --- |
| `src/elbo_description` | URDF, Xacro, motor calibration, and RViz |
| `src/elbo_hardware` | Local motor interface |
| `src/elbo_moveit_config` | MoveIt, Servo, and input programs |
| `src/elbo_cameras` | Camera launch, configuration, and intrinsic calibration |
| `hardware` | Printable STL, STEP and 3MF files of the Elbo parts, and the build guide |
| `cad/Elbo.sc` | SolidCraft source of the robot model |
| `config/hardware` | Your arm's motor calibration and limits, written by `pixi run calibrate` and not tracked by Git |
| `src/pick_ik` | Pinned upstream Pick IK |
| `src/feetech_ros2_driver` | Pinned upstream Feetech driver |

## Guides and source records

- [Build an Elbo: parts and assembly](hardware/README.md)
- [Robot description and motor calibration](src/elbo_description/README.md)
- [MoveIt and Servo](src/elbo_moveit_config/README.md)
- [Camera capture and calibration](src/elbo_cameras/README.md)
- [Pinned external sources](VENDORED.md)
- [Model attribution](src/elbo_description/ATTRIBUTION.md)

## Credits and license

Elbo is derived from the NormaCore ElRobot, which is licensed under Apache-2.0.
This workspace and the Elbo parts are also licensed under [Apache-2.0](LICENSE). See [NOTICE](NOTICE)
and the [model attribution](src/elbo_description/ATTRIBUTION.md) for the source and the list of changes.
