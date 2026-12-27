# Works out the joint angles of the pick-and-place waypoints, once and offline.
#
#   julia +dyad-3.6.0 --project=scripts scripts/plan_waypoints.jl
#
# Prints the `waypoints` for `ArmReference`. Each one is a position of the payload's centre in
# the arm's base frame with the tool pointing straight down, solved by Newton's method on the
# URDF's own kinematics.
using LinearAlgebra
include(joinpath(@__DIR__, "..", "test", "urdf_reference.jl"))

const PAYLOAD_OFFSET = 0.12   # flange to payload centre, m
const LIFT = 0.15
const PICK = [0.45, -0.25, 0.12]
const PLACE = [0.45, 0.25, 0.12]
const POSES = [PICK, PICK + [0, 0, LIFT], PLACE + [0, 0, LIFT], PLACE]
const TOOL_DOWN = [1.0 0 0; 0 -1 0; 0 0 -1]

function joint_angles(arm, position; q = [0.0, -1.4, 1.8, -1.97, -1.57, 0.0])
    flange = position - TOOL_DOWN * [0, 0, PAYLOAD_OFFSET]
    for _ in 1:100
        axes, _, T = walk(arm, q)
        E = TOOL_DOWN * T[1:3, 1:3]'
        miss = [flange - T[1:3, 4]; [E[3, 2] - E[2, 3], E[1, 3] - E[3, 1], E[2, 1] - E[1, 2]] / 2]
        norm(miss) < 1e-13 && return q
        J = reduce(hcat, [[cross(a.z, T[1:3, 4] - a.p); a.z] for a in axes])
        step = J \ miss
        q = q + step * min(1, 0.3 / maximum(abs, step))
    end
    error("no joint angles found for $position")
end

if abspath(PROGRAM_FILE) == @__FILE__()
    arm = read_urdf(joinpath(@__DIR__, "..", "urdf", "ur5e.urdf"))
    for p in POSES
        println(round.(joint_angles(arm, p); digits = 8), "  # ", p, " m, ", round(1000norm(p)), " mm from the base")
    end
end
