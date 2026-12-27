using RobotArmDemo
using DyadInterface: TransientAnalysis, symbolic_container
using LinearAlgebra
using SciMLBase
using Test

include("urdf_reference.jl")
include("../generated/tests.jl")

const G = 9.80665
const JOINTS = (:shoulder_pan_joint, :shoulder_lift_joint, :elbow_joint, :wrist_1_joint, :wrist_2_joint, :wrist_3_joint)
angles(arm) = [getproperty(arm, j).rev.phi for j in JOINTS]
speeds(arm) = [getproperty(arm, j).rev.w for j in JOINTS]
joint_torques(arm) = [getproperty(arm, j).rev.tau for j in JOINTS]
# Gear stiffness of the six drives, from `JointDrive` and `WristDrive`
const STIFFNESS = [25.0e3, 25.0e3, 25.0e3, 6.0e3, 6.0e3, 6.0e3]

# The expected values here come from `urdf_reference.jl`, which reads the URDF itself
# and shares no code with the importer or the Dyad model.
const REF = read_urdf(joinpath(@__DIR__, "..", "urdf", "ur5e.urdf"))

# The pick-and-place move. The limit is from DyadDemos#62, set before the first run.
const PLACE = [0.45, 0.25, 0.12]     # where the box belongs, from the arm's base, m
const T_MEASURE = 2.7 + 0.5          # half a second after the last move ends
const PLACEMENT_LIMIT = 2.0          # mm, with the 0.5 kg box

# The reference arm with the payload added as a point mass on the tool.
with_payload(arm, m) = [arm[1:end-1]; merge(arm[end], (body = (m = m, c = [0.0, 0.0, 0.12], I = zeros(3, 3)),))]

# Runs everything by default. The groups are independent, so they can also be run
# separately, for example `Pkg.test(test_args = ["move"])`.
const GROUPS = isempty(ARGS) ? ["inertia", "move", "contact", "drive", "controller", "place", "ensemble", "code", "tuning", "gripper", "cell"] : ARGS

for group in GROUPS
    include("test_$group.jl")
end
