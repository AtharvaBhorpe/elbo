# Build an Elbo

Elbo is a conversion of the [NormaCore ElRobot](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot).
You build an ElRobot with one motor fewer and four different printed parts.
This guide lists only what differs. For everything else, use the ElRobot files and manuals.

![Assembly animation of the Elbo follower](../docs/images/elbo-assembly.gif)
*Step-by-step assembly of the follower, rendered from the CAD model, in the order of the ElRobot manual.
Blue parts are new in Elbo, orange parts come from ElRobot, black parts are servos, purple discs are the servo (drive) horns, white discs are the idlers, grey parts are screws.
The horns and screws are simplified shapes placed at the holes of the model. Wires are not shown.*

![The Elbo leader (black) and follower (orange) on a desk](../docs/images/elbo-leader-and-follower.webp)
*The leader (front) and the follower (back). Both use the blue long upper arm.*

## What changes

| | ElRobot | Elbo |
| --- | --- | --- |
| Arm joints | 7 | 6 |
| Motors per arm, with gripper or handle | 8 | 7 |
| Upper arm | `Joint 2` and `Joint 3` brackets with motor 3 between them | One part, `Joint 2 Long` |
| Base shield | ElRobot `Base Shield` | Elbo `Base_Shield` |
| Motor IDs | 1 to 8 | 1 to 7 |

The base, turret, forearm, wrist, gripper, camera mount and the leader's handle are the ElRobot parts.

## Printed parts

Print these four parts for each arm, so twice for a leader and a follower:

| Part | STL | STEP |
| --- | --- | --- |
| Long upper arm | [`Joint_2_Long.stl`](stl/Joint_2_Long.stl) | [`Joint_2_Long.step`](step/Joint_2_Long.step) |
| Upper-arm shield, drive side | [`Joint_2_Long_Shield_Drive_Side.stl`](stl/Joint_2_Long_Shield_Drive_Side.stl) | [`Joint_2_Long_Shield_Drive_Side.step`](step/Joint_2_Long_Shield_Drive_Side.step) |
| Upper-arm shield, camera side | [`Joint_2_Long_Shield_Camera_Side.stl`](stl/Joint_2_Long_Shield_Camera_Side.stl) | [`Joint_2_Long_Shield_Camera_Side.step`](step/Joint_2_Long_Shield_Camera_Side.step) |
| Base shield | [`Base_Shield.stl`](stl/Base_Shield.stl) | [`Base_Shield.step`](step/Base_Shield.step) |

Do not print these ElRobot parts. Elbo does not use them:

- `Joint 2`
- `Joint 3`
- `Joint 2 Shield` (two pieces)
- `Joint 3 Shield Drive Side`
- `Joint 3 Shield Camera Side`
- `Base Shield`

Print every other part from the [ElRobot STL folder](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot/STL):
the follower parts for the follower, the leader parts for the leader.

### Print settings

[`print/elbo_parts_bambu_p1s_pla.3mf`](print/elbo_parts_bambu_p1s_pla.3mf) is the plate these four parts were printed from:
a Bambu Lab P1S profile in Bambu Studio, for generic PLA. It opens in Bambu Studio and OrcaSlicer.

| | Setting |
| --- | --- |
| Nozzle and layers | 0.4 mm nozzle, 0.2 mm layers |
| Default | 2 walls, 15 % infill, tree supports, automatic brim |
| `Joint_2_Long` | 4 walls, 25 % infill, outer brim 8 mm, and 100 % infill at the shoulder end (a modifier in the 3MF) |
| Both upper-arm shields | No supports |

The STL files are in the assembled position, not the print position.
If you slice them yourself, lay each part flat as in the 3MF.

## Bought parts

Use the [ElRobot bill of materials](https://github.com/norma-core/norma-core/tree/main/hardware/elrobot#%EF%B8%8F-bill-of-materials-bom) with these changes:

- **Motors:** 7 per arm instead of 8, so 14 for a leader and a follower.
- **Leader motors:** this build uses the 12 V ST3215 in the leader as well, with a 12 V supply.
  ElRobot specifies 7.4 V motors with a lower gear ratio for the leader, which are easier to move by hand.

## Assembly

![The follower](../docs/images/elbo-follower.webp)

Follow the [ElRobot follower manual](https://github.com/norma-core/norma-core/blob/main/hardware/elrobot/manual-follower.pdf)
and the [leader manual](https://github.com/norma-core/norma-core/blob/main/hardware/elrobot/manual-leader.pdf), with these differences:

1. Use the Elbo `Base_Shield` in place of the ElRobot `Base Shield`.
2. Leave out motor 3 and the `Joint 2` and `Joint 3` brackets.
3. Press the elbow motor into the top of `Joint_2_Long` and screw it in. In ElRobot this is motor 4; in Elbo it is motor 3.
4. Mount `Joint_2_Long` on the shoulder motor (motor 2) in place of `Joint 2`.
5. Fit the two long shields in place of the `Joint 2` and `Joint 3` shields.
6. Continue with the manual from the forearm (`Joint 4`).

Fit every servo so that its JST connectors face the left side of the arm, opposite the servo (drive) horns of the shoulder, elbow and wrist. The servo wires then run down that one side.

The animation above shows the order for the follower.

Set the motor IDs before or after assembly as described in [Set the motor IDs](../README.md#set-the-motor-ids).
Then calibrate the arm: [Calibrate the motors](../README.md#calibrate-the-motors).

## CAD source

[`cad/Elbo.sc`](../cad/Elbo.sc) is the SolidCraft model of the follower. The robot model in
`src/elbo_description` takes its frames, masses and inertias from this file.
The files in this folder are exported from the version of the model that was printed.

## License

The ElRobot design is licensed under Apache-2.0 by NormaCore. The Elbo parts are derived from it
and are also licensed under [Apache-2.0](../LICENSE). See the [attribution](../src/elbo_description/ATTRIBUTION.md).
