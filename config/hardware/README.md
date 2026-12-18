# Machine-specific motor calibration

`pixi run calibrate` writes the calibration for your arm here.
The pixi tasks expect the robot ID `elbo`:

- `elbo.json`
- `elbo.state.yaml`
- `elbo.control.yaml`
- `elbo.joint_limits.yaml`

The real-robot tasks fail with a clear error until these files exist.
See the [description guide](../../src/elbo_description/README.md#calibrate-the-physical-arm).

They also refuse calibration files from another arm, such as the ElRobot.
Its motor IDs mean different joints.
