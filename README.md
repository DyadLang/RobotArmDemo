# RobotArmDemo

<img src="./assets/icon.svg" width="96" align="right"/>

Does a robot arm still place parts accurately when the payload and joint friction change?
This demo will answer that before anyone touches hardware, using a 6-axis UR5e arm imported
from its published URDF.

Built with [Dyad](https://help.juliahub.com/dyad).

> **Status: starting point.** The arm is imported and checked, and it can move between two
> poses. The full demo is planned in
> [DyadDemos#62](https://github.com/DyadLang/DyadDemos/issues/62). See
> [What is not here yet](#what-is-not-here-yet).

## Getting started

This demo needs Dyad 3.6. [Install Dyad Studio](https://juliahub.com/products/dyad-download),
clone this repository and open the folder. From a terminal:

```sh
julia +dyad-3.6.0 --project=. -e "using Pkg; Pkg.instantiate(); Pkg.test()"
```

The three test groups can also run separately, for example `Pkg.test(test_args = ["move"])`.
Each takes about two minutes, mostly compiling.

## The model

| Component | What it models |
|---|---|
| `UR5eArm` | the arm: seven links and six joints, with a drive flange on every joint |
| `JointMoveController` | a smooth move between two poses, with a spring and damper on each joint |
| `SphereContact` | 3D contact with friction between two spheres, for the gripper to build on |

| Analysis | What it runs |
|---|---|
| `TestArmMoveTransient` | the arm moves between two poses and holds |
| `TestArmReleaseTransient` | the arm released from rest with free joints |
| `TestContactDropTransient` | a ball dropped onto another |

Gravity must point along the arm's −z axis: use `World(n = [0, 0, -1])`. The library default is
−y, which would mount the arm sideways.

## Importing the arm

`dyad/ur5e_arm.dyad` is written by a script. To regenerate it:

```sh
julia +dyad-3.6.0 --project=scripts -e "using Pkg; Pkg.instantiate()"
julia +dyad-3.6.0 --project=scripts scripts/import_urdf.jl
dyad compile .
```

The script runs `urdf2dyad` from MultibodyComponents, then adds a drive flange to each joint,
which the importer leaves out when a joint has no damping. It also adds mounting frames at the
base and tool. Meshes aren't imported, so links are drawn as plain cylinders.

## How it was checked

The tests compare the model with `test/urdf_reference.jl`, which reads the URDF itself and
shares no code with the importer:

- **Geometry:** tool position within 1 µm, and matching orientation, at three points of a move.
- **Masses and inertias:** joint accelerations on release within 0.01 %.
- **Holding torque:** within 0.01 N·m of the arm's own weight.

## What is not here yet

- **Joint drives.** Ideal torque sources stand in for the motor, gearbox flex and friction.
- **Gravity and gearbox-deflection correction.** Without it the tool settles 16.5 mm from its
  target in `TestArmMoveTransient`. The demo's limit is 2 mm.
- **Payload, gripper, box and table.** `SphereContact` handles spheres only.
- **Randomized runs and C code** for the controller.

## Sources

The UR5e description is from
[Universal Robots](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) under
the BSD-3-Clause licence. See [`urdf/README.md`](./urdf/README.md) for the exact version and
[`urdf/LICENSE`](./urdf/LICENSE) for the licence. Controller gains and contact parameters are
choices made for this demo, not measured values. Universal Robots is not involved in this demo.
