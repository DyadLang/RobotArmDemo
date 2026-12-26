# RobotArmDemo

<img src="./assets/icon.svg" width="96" align="right"/>

Does a robot arm still place parts accurately when the payload and joint friction change?
This demo will answer that before anyone touches hardware, using a 6-axis UR5e arm imported
from its published URDF.

<img src="./assets/arm.png" width="420" alt="The arm carrying a box, halfway through its move"/>

Built with [Dyad](https://help.juliahub.com/dyad).

**With 5 kg on the tool, the arm puts the part down 5.4 mm from where it belongs. A small
correction in the controller brings that to 0.3 mm.** About 2 mm of the error is the gears winding
up, which the motor encoders can't see. The rest is payload weight the controller didn't know
about.

> **Status: first milestone.** The arm has real joint drives and places a box that is fixed to
> its tool. The full demo is planned in
> [DyadDemos#62](https://github.com/DyadLang/DyadDemos/issues/62). See
> [What is not here yet](#what-is-not-here-yet).

## Getting started

This demo needs Dyad 3.6. [Install Dyad Studio](https://juliahub.com/products/dyad-download),
clone this repository and open the folder. From a terminal:

```sh
julia +dyad-3.6.0 --project=. -e "using Pkg; Pkg.instantiate(); Pkg.test()"
```

The six test groups can also run separately, for example `Pkg.test(test_args = ["place"])`.
Each takes two to five minutes, mostly compiling.

To see the correction work, run the same move with it off and on:

```julia
using RobotArmDemo
using DyadInterface: symbolic_container
for analysis in (Place5kg, Place5kgCorrected)
    result = analysis()
    println(result.sol(3.2, idxs = symbolic_container(result).error), " mm")
end
```

## Placement accuracy

The arm lifts a box, carries it across and lowers it, in 2.4 s. The place position is
0.45 m in front of the arm, 0.25 m to the side and 0.12 m up: 529 mm from the base. The error is
the distance of the box from there, 0.5 s after the move ends.

| Payload | Correction | Placement error |
|---|---|---|
| 0.5 kg | off | 1.65 mm |
| 0.5 kg | on | 0.34 mm |
| 5 kg | off | 5.37 mm |
| 5 kg | on, told the right payload | 0.32 mm |
| 5 kg | on, told the right payload, gear twist ignored | 2.16 mm |
| 5 kg | on, but told 0.5 kg | 4.07 mm |

The limits were set before the first run: at most 2 mm with 0.5 kg, and the correction must
remove at least half of the error with 5 kg. It removes 94 %.

"Off" means the controller holds up the arm's own weight but doesn't know about the payload or
the gears. The correction only works if it is told the right payload: with the wrong one it
removes a quarter of the error. The 0.3 mm that is left is friction: without it, the corrected
error is below 0.01 mm.

![Distance of the box from its planned position during the move, for the 5 kg payload](./assets/placement_error.png)

## The model

| Component | What it models |
|---|---|
| `UR5eArm` | the arm: seven links and six joints, with a drive flange on every joint |
| `JointDrive` | a motor, a 100:1 strain-wave gear with elasticity, and friction; the large joints |
| `WristDrive` | the same drive with the values of a wrist joint |
| `DrivenArm` | the arm with a drive on each joint; encoders on the motor side |
| `ArmReference` | the planned motion through a list of poses |
| `ArmController` | tracks the plan from the motor encoders, with the payload and gear correction |
| `UR5eStatics` | what the controller knows about the arm: holding torque and tool position |
| `Payload` | a solid box fixed to the tool |
| `RigidPickPlace` | all of it together |
| `JointMoveController` | a plain move between two poses with no weight compensation, kept for comparison |
| `SphereContact` | 3D contact with friction between two spheres, for the gripper to build on |

| Analysis | What it runs |
|---|---|
| `Place500g`, `Place500gCorrected` | the 0.5 kg box, correction off and on |
| `Place5kg`, `Place5kgCorrected` | the 5 kg payload, correction off and on |
| `Place5kgPayloadOnly` | 5 kg, right payload, gear twist ignored |
| `Place5kgWrongPayload` | 5 kg, but the controller is told 0.5 kg |

The `Test...Transient` analyses check single parts: a drive on its own, the arm released from
rest, a move without weight compensation, and a ball dropped onto another.

### How the correction works

A gear with stiffness `K` carrying a torque `T` winds up by `T / K`. The encoder sits before the
gear, so the controller thinks the joint is where the motor is. `ArmController` works out the
torque each joint needs to hold the arm and the payload, adds it to its command, and moves each
motor ahead by `T / K`.

### Drive parameters

| | Large joints | Wrists | Where it comes from |
|---|---|---|---|
| Torque limit | 150 N·m | 28 N·m | the effort limits in the URDF |
| Gear ratio | 100 | 100 | design choice |
| Gear stiffness | 25 kN·m/rad | 6 kN·m/rad | gear catalogue, below |
| Coulomb friction, at the joint | 3 N·m | 1 N·m | assumed |
| Viscous friction, at the joint | 1.5 N·m·s/rad | 0.5 N·m·s/rad | assumed |
| Gear damping | 30 N·m·s/rad | 3 N·m·s/rad | assumed |
| Rotor inertia | 1e-4 kg·m² | 1e-5 kg·m² | assumed |

The motor's current is taken as ideal, so its winding and back-EMF don't affect the motion, and
there is no voltage or speed limit. The largest speed in the move is 1.6 rad/s, about half of the
URDF's limit.

The stiffness was checked against Table 043-1 of the [Harmonic Drive CSG/CSF
catalogue](https://www.electromate.com/media/assets/catalog-library/pdfs/harmonic-drive/harmonic_csf_csg_catalog.pdf).
A size 25 gear is listed at 31 to 57 kN·m/rad, rising with torque, with a minimum of about 80 %
of that; 25 kN·m/rad is the low end. A size 14 gear is listed at 4.7 to 7.1 kN·m/rad. Which
gears a UR5e uses isn't published, so the sizes are a guess from the torque limits. A real gear
gets stiffer as it is loaded; the model uses one value.

### Solver

The six-drive arm is stiff, so the analyses keep Dyad's default choice of an implicit solver,
which picks Rodas5P. A 3.5 s pick-and-place move takes about 2 s to solve at a tolerance of
1e-8, on one core of a Neoverse-N1 server, after compiling. The two drive tests that aren't
stiff use `ODEAlg.Auto()`, which takes about half the steps there at the same accuracy.

Gravity must point along the arm's −z axis: use `World(n = [0, 0, -1])`. The library default is
−y, which would mount the arm sideways.

## Importing the arm

`dyad/ur5e_arm.dyad` and `dyad/ur5e_statics.dyad` are written by a script. To regenerate them:

```sh
julia +dyad-3.6.0 --project=scripts -e "using Pkg; Pkg.instantiate()"
julia +dyad-3.6.0 --project=scripts scripts/import_urdf.jl
dyad compile .
```

The script runs `urdf2dyad` from MultibodyComponents, then adds a drive flange to each joint,
which the importer leaves out when a joint has no damping. It also adds mounting frames at the
base and tool, and writes the controller's `UR5eStatics` from the same numbers. Meshes aren't
imported; the links are drawn as cylinders of roughly the right size.

The poses in `RigidPickPlace` were worked out once with `scripts/plan_waypoints.jl`, which
solves for the joint angles that put the box at each position with the tool pointing down. The
two pictures on this page come from `scripts/figures/make_figures.jl`.

## How it was checked

The tests compare the model with `test/urdf_reference.jl`, which reads the URDF itself and
shares no code with the importer:

- **Geometry:** tool position within 1 µm, and matching orientation, at three points of a move.
- **Masses and inertias:** joint accelerations on release within 0.01 %.
- **Holding torque:** within 0.001 N·m of the weight of the arm and a 5 kg payload.
- **The controller's holding torque and tool position:** the same to 1e-6 N·m and 0.01 µm along
  the move.

A drive on its own is checked against hand calculations: the gear winds up by torque divided by
stiffness, friction holds the joint below its limit and sets the speed above it, and the torque
stops at its limit.

Friction is a smooth curve, so a joint that should stick creeps very slowly instead. With the
pick-and-place arm at rest that moves the box by about 0.005 mm per second.

## What is not here yet

- **Gripper, box on a table, and contact.** The box is fixed to the tool. `SphereContact`
  handles spheres only.
- **Randomized runs** over payload, friction and timing.
- **C code** for the controller, and tuning with gradients.

## Sources

The UR5e description is from
[Universal Robots](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) under
the BSD-3-Clause licence. See [`urdf/README.md`](./urdf/README.md) for the exact version and
[`urdf/LICENSE`](./urdf/LICENSE) for the licence. Controller gains, the drive values marked
"assumed" and the contact parameters are choices made for this demo, not measured values. Universal Robots is not involved in this demo.
