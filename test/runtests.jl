using RobotArmDemo
using DyadInterface: symbolic_container
using LinearAlgebra
using SciMLBase
using Test

include("urdf_reference.jl")
include("../generated/tests.jl")

const G = 9.80665
angles(m) = [m.arm.shoulder_pan_joint.rev.phi, m.arm.shoulder_lift_joint.rev.phi, m.arm.elbow_joint.rev.phi,
             m.arm.wrist_1_joint.rev.phi, m.arm.wrist_2_joint.rev.phi, m.arm.wrist_3_joint.rev.phi]
speeds(m) = [m.arm.shoulder_pan_joint.rev.w, m.arm.shoulder_lift_joint.rev.w, m.arm.elbow_joint.rev.w,
             m.arm.wrist_1_joint.rev.w, m.arm.wrist_2_joint.rev.w, m.arm.wrist_3_joint.rev.w]

# The expected values here come from `urdf_reference.jl`, which reads the URDF itself
# and shares no code with the importer or the Dyad model.
const REF = read_urdf(joinpath(@__DIR__, "..", "urdf", "ur5e.urdf"))

# Runs everything by default. The groups are independent, so they can also be run
# separately, for example `Pkg.test(test_args = ["move"])`.
const GROUPS = isempty(ARGS) ? ["inertia", "move", "contact", "drive"] : ARGS

for group in GROUPS
    include("test_$group.jl")
end
