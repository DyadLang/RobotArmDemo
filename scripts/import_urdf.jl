# Writes dyad/ur5e_arm.dyad from urdf/ur5e.urdf with MultibodyComponents' URDF importer.
#
#   julia +dyad-3.6.0 --project=scripts scripts/import_urdf.jl
#
# The importer does the kinematics, masses and inertias. This script adds what a
# reusable arm needs:
#   - it drops links that are only named frames (no mass, and names Dyad can't use);
#   - it exposes each joint's drive flange, because the UR5e joints have zero damping
#     and the importer only adds the flange to damped joints;
#   - it replaces the importer's fixed world with mounting frames at base and tool.
using MultibodyComponents, LightXML, Graphs, MetaGraphsNext, JuliaFormatter

const ROOT = joinpath(@__DIR__, "..")
const JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

function chain_only(urdf)
    doc = parse_file(urdf)
    robot = LightXML.root(doc)
    for joint in collect(get_elements_by_tagname(robot, "joint"))
        attribute(joint, "name") in JOINTS || unlink(joint)
    end
    for link in collect(get_elements_by_tagname(robot, "link"))
        find_element(link, "inertial") === nothing && unlink(link)
    end
    path = joinpath(mktempdir(), "ur5e.urdf")
    save_file(doc, path)
    return path
end

function import_arm(; urdf = joinpath(ROOT, "urdf", "ur5e.urdf"), out = joinpath(ROOT, "dyad", "ur5e_arm.dyad"))
    lines = strip.(split(urdf2dyad(chain_only(urdf)), '\n'))
    parts = filter(l -> occursin(" = MultibodyComponents.", l) && !startswith(l, "world"), lines)
    parts = map(parts) do l
        occursin("URDFRevolute", l) ? replace(l, r"\)$" => ", axisflange = true)") : l
    end
    links = filter(l -> startswith(l, "connect(") && !occursin("world", l), lines)
    @assert count(contains("URDFRevolute"), parts) == 6 && length(links) == 12
    open(out, "w") do io
        print(io, """
        # Written by scripts/import_urdf.jl from urdf/ur5e.urdf. Change those, not this file.

        \"\"\"
        UR5e robot arm: link masses, inertias and joint positions from the published URDF.

        `frame_base` is the URDF's `base_link`: z up, x forward. `frame_tool` is its `tool0`,
        on the wrist flange with z pointing out. `axis[i]` and `support[i]` are the two sides of
        joint `i`, from the shoulder pan to the last wrist joint; connect a drive between them.
        \"\"\"
        component UR5eArm
          frame_base = Frame3D() {^frame_base}
          frame_tool = Frame3D() {^frame_tool}
          axis = [Spline() for i in 1:6] {^axis}
          support = [Spline() for i in 1:6] {^support}
          "Joint angles at the start"
          parameter q0::Angle[6] = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
          "Turns the controller's base frame to face forward (URDF joint base_link-base_link_inertia)"
          base_turn = MultibodyComponents.FixedRotation(r = [0, 0, 0], n = [0.0, 0.0, 1.0], angle = 3.141592653589793, render = false)
        """)
        foreach(p -> println(io, "  ", p), parts)
        println(io, "relations")
        for (i, j) in enumerate(JOINTS)
            println(io, "  initial $j.rev.phi = q0[$i]\n  initial $j.rev.w = 0.0")
        end
        println(io, "  connect(frame_base, base_turn.frame_a)\n  connect(base_turn.frame_b, base_link_inertia.frame_a)")
        foreach(l -> println(io, "  ", l), links)
        println(io, "  # tool0 and the last wrist link share a frame\n  connect(wrist_3_link.frame_a, frame_tool)")
        for (i, j) in enumerate(JOINTS)
            println(io, "  connect(axis[$i], $j.axis)\n  connect(support[$i], $j.support)")
        end
        print(io, """
        metadata {
  "Dyad": {"icons": {"default": "dyad://RobotArmDemo/UR5eArm.svg"}},
  "_links": {
    "frame_base": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": 450, "y1": 950, "x2": 550, "y2": 1050, "rot": 0}}}},
    "frame_tool": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": 950, "y1": 450, "x2": 1050, "y2": 550, "rot": 0}}}},
    "axis": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": -50, "y1": 250, "x2": 50, "y2": 350, "rot": 0}}}},
    "support": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": -50, "y1": 650, "x2": 50, "y2": 750, "rot": 0}}}}
  }
}
        end
        """)
    end
    return out
end

abspath(PROGRAM_FILE) == @__FILE__() && println("wrote ", import_arm())
