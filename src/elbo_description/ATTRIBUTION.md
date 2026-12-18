# Attribution and licenses

Elbo is a redesign of the NormaCore ElRobot follower arm.

## Robot model

| Field | Value |
| --- | --- |
| Source | [norma-core/norma-core](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot) |
| Source file | [`hardware/elrobot/simulation/elrobot_follower.urdf`](https://github.com/norma-core/norma-core/blob/8216c1bd87f36b1f64456cf78d21e7f4c2321cdc/hardware/elrobot/simulation/elrobot_follower.urdf) |
| Revision | `8216c1bd87f36b1f64456cf78d21e7f4c2321cdc` |
| Directory license | Apache-2.0 ([`hardware/elrobot/LICENSE`](https://github.com/norma-core/norma-core/blob/8216c1bd87f36b1f64456cf78d21e7f4c2321cdc/hardware/elrobot/LICENSE)) |
| Repository license | MIT ([`LICENSE`](https://github.com/norma-core/norma-core/blob/8216c1bd87f36b1f64456cf78d21e7f4c2321cdc/LICENSE)) |
| License texts | `LICENSES/Apache-2.0.txt`, `LICENSES/MIT.txt` |

Changes from the original:

- Motor 3 and its joint are removed. The arm has six axes instead of seven.
- A longer upper-arm link with its own shields replaces the parts around motor 3.
- The base shield is a reworked part.
- Printable files of the new parts are in `hardware/`.
- Joints are renumbered. Original motors 1, 2, 4, 5, 6, 7 and 8 are now IDs 1 to 7.
- `joint_2` and `joint_3` have tighter limits, because the new parts touch beyond them.
- Link frames, masses and inertias are recalculated from `cad/Elbo.sc`.
- `base_link` follows REP 103, and tool and camera frames are added.
- Each link is one mesh with fewer triangles. The measured deviation is at most 0.25 mm.

The gripper, its camera mount, the motor effort and speed limits, the gripper ratio,
and the limits of the other joints follow the original design.

## Software

The workspace is adapted from the ElRobot workspace by the same author.
The motor PID preset (P 16, I 0, D 0) follows norma-core's `software/drivers/st3215` driver
at the revision above.

The original integration code and documentation use Apache-2.0.
Upstream assets keep their licenses and notices.
