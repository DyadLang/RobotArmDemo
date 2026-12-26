using RobotArmDemo
using DyadInterface: symbolic_container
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

# Runs everything by default. The groups are independent, so they can also be run
# separately, for example `Pkg.test(test_args = ["move"])`.
const GROUPS = isempty(ARGS) ? ["inertia", "move", "contact", "drive"] : ARGS

for group in GROUPS
    include("test_$group.jl")
end
