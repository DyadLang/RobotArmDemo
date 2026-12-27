# RobotArmDemo

<img src="./assets/icon.svg" width="96" align="right"/>

Does a robot arm still place parts accurately when the payload and joint friction change?
This demo will answer that before anyone touches hardware, using a 6-axis UR5e arm imported
from its published URDF.

<img src="./assets/cell.png" width="480" alt="The arm carrying a box in its gripper, on the way across the table"/>

Built with [Dyad](https://help.juliahub.com/dyad).

**With 5 kg on the tool, the arm puts the part down 5.4 mm from where it belongs. A small
correction in the controller brings that to 0.3 mm.** About 2 mm of the error is the gears winding
up, which the motor encoders can't see. The rest is payload weight the controller didn't know
about.

It is the demo planned in [DyadDemos#62](https://github.com/DyadLang/DyadDemos/issues/62):

- a [pick-and-place move](#picking-the-box-up) in which only friction holds the box
- [1000 randomized runs](#randomized-runs) of the placement error
- the controller at 1 kHz and [as C code](#the-controller-as-c-code)
- [gains tuned](#tuning-the-gains) with gradients through the whole model

## Getting started

This demo needs Dyad 3.6. [Install Dyad Studio](https://juliahub.com/products/dyad-download),
clone this repository and open the folder. From a terminal:

```sh
julia +dyad-3.6.0 --project=. -e "using Pkg; Pkg.instantiate(); Pkg.test()"
```

The eleven test groups can also run separately, for example `Pkg.test(test_args = ["place"])`.
Each takes two to seven minutes, mostly compiling.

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

Here the box is fixed to the tool. The arm lifts it, carries it across and lowers it, in 2.4 s. The place position is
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

The arm starts with its gears unloaded, so the box first drops a few millimetres before the
controller catches it. That is over before the move starts.

## Picking the box up

In `PickAndPlace` the arm takes the 0.5 kg box from a table with a two-finger gripper, puts it
down and moves away. Nothing holds the box but friction between it and the finger pads.

| | |
|---|---|
| Distance of the box from its place, 0.5 s after the arm has lowered it | 0.09 mm |
| How far the box slides through the gripper on the way | 0.02 mm |

`PickAndPlaceNoFriction` is the same move with pads that have no friction. The gripper slips off
and the box stays on the table.

![Model of the cell: plan, controller, arm, gripper, contacts, box and table](./assets/cell_diagram.svg)

This is one model: the controller, the drives, the arm and the contacts are solved together,
without exchanging data between separate simulations.

The pads press on the box with 30 N each. With a friction coefficient of 0.6 that can hold at most
3.7 kg, so the runs with 5 kg use a box that is fixed to the tool.

## Randomized runs

`PlacementEnsemble` repeats the move 1000 times with the correction on, and
`PlacementEnsembleUncorrected` does the same 1000 moves with it off. Each run draws a payload
between 0 and 5 kg, changes the friction of every joint by up to 30 %, and starts each of the
three moves up to 5 ms early or late. The controller is told the payload. The draws come from a
fixed seed.

| | Correction off | Correction on |
|---|---|---|
| Failed runs | 0 | 0 |
| Placement error, median | 3.46 mm | 0.35 mm |
| Placement error, 95 % of runs are below | 5.15 mm | 0.42 mm |
| Placement error, largest | 5.45 mm | 0.46 mm |
| Runs above 2 mm | 837 | 0 |
| Largest error during the move, median | 5.07 mm | 1.98 mm |
| Largest error during the move, largest | 8.05 mm | 2.87 mm |

![Placement error of every run against its payload](./assets/ensemble.png)

The payload explains nearly all of the spread without the correction, and friction most of what is
left with it. The timing moves the placement error by less than 0.01 mm: a late move also ends
late, and the error is measured half a second after that. These runs use the controller in
continuous time, not at 1 kHz.

A run failed if the solver didn't reach the end. The speed was about 22,000 runs per hour on 8
cores of a Neoverse-N1 server, plus about 5 minutes to compile. To use all your cores, start
Julia with `--threads=auto`:

```julia
using RobotArmDemo
result = PlacementEnsemble()     # result.runs is a table with one row per run
```

## The controller as C code

`JointControllerCode` writes C code for one large joint's controller, and `ArmControllerCode`
for all six joints with the arm and payload weight. The files go to a new temporary folder, or
to the `folder` you give.

```julia
code = ArmControllerCode()
code.folder                      # top.c, top.h, parameters.h, synchjulia.h
```

`top.h` describes the function to call at each sample. The gains aren't in `top.c`: the function
takes them as an argument, and `parameters.h` has their values. To use other gains, set them on
the model as `WristControllerCode` does. The analysis also compiles the C code, which needs the
C library's headers (on macOS, the Xcode command line tools).

The test records what goes into and comes out of the Dyad controller at each of 3500 samples of
the 5 kg move, then feeds the same inputs to the C code.

| | Largest relative difference | Limit | Machine code |
|---|---|---|---|
| One joint | 0 | 1e-6 | 236 bytes |
| Six joints with the arm model | 4.4e-14 | 1e-6 | 9.8 kB |

The six joints share the same code and differ only in their gains and gear stiffness. The sizes
are for 64-bit ARM with `clang -O2`. They include the sine and cosine that the arm model needs.
One call of the full controller takes about 0.03 ms on the server above, of the 1 ms it has.

In `SampledPlace5kg` the controller runs 1000 times per second on sampled encoder values, as on
a real robot. The planned path is worked out at the same rate; many robots plan at 125 to 500
Hz. The box lands 0.32 mm from its place, the same as in continuous time.

## Tuning the gains

`TuneGains5kg` tunes the twelve gains of the controller so that the 5 kg box follows its planned
path more closely. It takes gradients through the solution of the whole model.

| | Starting gains | Tuned gains |
|---|---|---|
| Position gains, N·m/rad | 10 000 (large), 1000 (wrists) | 20 000 (large), 2000, 2000, 1000 (wrists) |
| Speed gains, N·m·s/rad | 250 (large), 20 (wrists) | 238, 500, 500 (large), 17, 21, 20 (wrists) |
| Error during the move, RMS | 1.28 mm | 0.76 mm |
| Error during the move, largest | 2.71 mm | 1.55 mm |

One gradient for all twelve gains takes about 6 s on 4 cores, and one simulation takes 0.5 s.
With only twelve gains, forward finite differences are faster, about 2 s, but their error
depends on the step: 0.05 to 1.2 % for the two steps tried. The gradient agrees with careful
central differences to 1e-5 or better, except for the last wrist, whose gains hardly move the
box.

Most of the gains end at the limit of twice their starting value. In continuous time, stiffer
always tracks better; what stops a real controller is its sample rate. So the limit is a choice:
simply doubling every gain gives 0.765 mm RMS, against 0.762 mm for the tuned ones.
`SampledPlace5kgTuned` checks the tuned gains: at 1 kHz the tuned gains also give 0.76 mm RMS,
and they place the box within 0.08 mm. The other analyses keep the starting gains.

## The model

| Component | What it models |
|---|---|
| `UR5eArm` | the arm: seven links and six joints, with a drive flange on every joint |
| `JointDrive` | a motor, a 100:1 strain-wave gear with elasticity, and friction; the large joints |
| `WristDrive` | the same drive with the values of a wrist joint |
| `DrivenArm` | the arm with a drive on each joint; encoders on the motor side |
| `ArmReference` | the planned motion through a list of poses |
| `JointController` | tracks one joint's plan from its motor encoder, with the gear correction |
| `ArmController` | six joint controllers, with the weight of the arm and the payload |
| `UR5eStatics` | what the controller knows about the arm: holding torque and tool position |
| `Payload` | a solid box fixed to the tool |
| `LooseBox` | the same box, free to move |
| `Gripper` | two parallel fingers with flat pads, moved by a `GripperDrive` |
| `GripperDrive` | the gripper's motor, with a limited force |
| `FaceContact` | contact with friction between points on one body and a flat face of another |
| `GripperContact` | the two pads against the sides of a box |
| `RigidPickPlace` | the arm, its controller and a box fixed to the tool |
| `SampledPickPlace` | the same, with the controller on a 1 kHz clock |
| `PickPlaceCell` | the arm, its controller, the gripper, a loose box and a table |
| `JointMoveController` | a plain move between two poses with no weight compensation, kept for comparison |
| `SphereContact` | contact with friction between two spheres; `FaceContact` is built like it |

| Analysis | What it runs |
|---|---|
| `Place500g`, `Place500gCorrected` | the 0.5 kg box, correction off and on |
| `Place5kg`, `Place5kgCorrected` | the 5 kg payload, correction off and on |
| `Place5kgPayloadOnly` | 5 kg, right payload, gear twist ignored |
| `Place5kgWrongPayload` | 5 kg, but the controller is told 0.5 kg |
| `PickAndPlace`, `PickAndPlaceNoFriction` | the 0.5 kg box picked up with the gripper, with and without friction at the pads |
| `SampledPlace5kg`, `SampledPlace5kgTuned` | 5 kg with the controller at 1 kHz, starting and tuned gains |
| `PlacementEnsemble`, `PlacementEnsembleUncorrected` | 1000 randomized moves, correction on and off |
| `JointControllerCode`, `WristControllerCode`, `ArmControllerCode` | C code of the controller |
| `TuneGains5kg` | gains tuned with gradients |

`EnsembleRunner`, `ControllerCode` and `ControllerTuning` are the general forms of the last three.
Extend them to use another model or other settings.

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

### Contact parameters

| | | Where it comes from |
|---|---|---|
| Stiffness of a pad, or of the box on the table | 1e5 N/m | DyadDemos#62 |
| Damping | 100 N·s/m | DyadDemos#62 |
| Friction coefficient | 0.6 | DyadDemos#62 |
| Force of the gripper's motor | 60 N | assumed |
| Mass of the gripper | 0.8 kg | assumed |

A pad touches the box at its four corners, and the box touches the table at its four lower
corners. Friction fades out below a slip speed of 0.1 mm/s, so a held box creeps very slowly.

### Solver

The six-drive arm is stiff, so the analyses keep Dyad's default choice of an implicit solver,
which picks Rodas5P. A 3.5 s pick-and-place move takes about 1 s to solve at a tolerance of 1e-8,
on one core of a Neoverse-N1 server. Calling the analysis again takes about 6 s, because the
model is simplified again, and the first call takes about 3 minutes. The 5.2 s move with the
gripper takes about 4 s to solve at 1e-7, and its result doesn't change with a tighter tolerance.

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

The poses in `ArmReference` and `PickPlaceCell` were worked out once with
`scripts/plan_waypoints.jl`, which solves for the joint angles that put the box at each position
with the tool pointing down. The pictures on this page come from
`scripts/figures/make_figures.jl`.

## How it was checked

The tests compare the model with `test/urdf_reference.jl`, which reads the URDF itself and
shares no code with the importer:

- **Geometry:** tool position within 1 µm, and matching orientation, at three points of a move.
- **Masses and inertias:** joint accelerations on release within 0.01 %.
- **Holding torque:** within 0.001 N·m of the weight of the arm and a 5 kg payload.
- **Placement without friction:** the same as a hand calculation from the URDF to 0.001 mm.
- **The controller's holding torque and tool position:** the same to 1e-6 N·m and 0.01 µm along
  the move.

A drive on its own is checked against hand calculations: the gear winds up by torque divided by
stiffness, friction holds the joint below its limit and sets the speed above it, and the torque
stops at its limit.

The contact is checked in the same way. A box on a table stays when it is pushed with 2 N, and
speeds up as calculated when pushed with 4 N; friction can hold 2.9 N. In the closed gripper each
pad carries 30 N and the two together carry the box's weight.

Friction is a smooth curve, so a joint that should stick creeps very slowly instead. With the
pick-and-place arm at rest that moves the box by about 0.005 mm per second.

## What the model leaves out

- The motors' current is ideal: no winding, back-EMF, voltage or speed limit.
- The gears have elasticity but no backlash, and one stiffness at every load.
- The gripper's pads touch only the two sides of the box, and the arm itself touches nothing.
- The controller doesn't measure the payload. It is told the mass.

## Sources

The UR5e description is from
[Universal Robots](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) under
the BSD-3-Clause licence. See [`urdf/README.md`](./urdf/README.md) for the exact version and
[`urdf/LICENSE`](./urdf/LICENSE) for the licence. Controller gains, the drive values marked
"assumed" and the contact parameters are choices made for this demo, not measured values. Universal Robots is not involved in this demo.
