# Writes dyad/ur5e_arm.dyad from urdf/ur5e.urdf with MultibodyComponents' URDF importer.
#
#   julia +dyad-3.6.0 --project=scripts scripts/import_urdf.jl
#
# The importer does the kinematics, masses and inertias. This script adds what a
# reusable arm needs:
#   - it drops links that are only named frames (no mass, and names Dyad can't use);
#   - it exposes each joint's drive flange, because the UR5e joints have zero damping
#     and the importer only adds the flange to damped joints;
#   - it replaces the importer's fixed world with mounting frames at base and tool;
#   - it draws each link with a few cylinders, because the importer doesn't read meshes
#     and would draw all seven links as the same short cylinder.
using MultibodyComponents, LightXML, Graphs, MetaGraphsNext, JuliaFormatter

const ROOT = joinpath(@__DIR__, "..")
const JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

# What the arm looks like: tubes and joint housings, sized by eye around the URDF's joint
# positions. Each is (start, direction, length, radius) in metres in the link's frame. They
# are for animations only and have no mass.
const GREY = [0.72, 0.75, 0.78, 1.0]
const BLUE = [0.35, 0.58, 0.74, 1.0]
const X, Y, Z = [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]
const XBACK, YBACK = [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]
const SHAPES = [
    "base_link_inertia" => [(GREY, [0.0, 0.0, 0.0], Z, 0.09, 0.075)],
    "shoulder_link" => [(GREY, [0.0, 0.0, -0.07], Z, 0.13, 0.06), (BLUE, [0.0, -0.07, 0.0], Y, 0.02, 0.055)],
    "upper_arm_link" => [(GREY, [0.0, 0.0, 0.138], XBACK, 0.425, 0.045), (GREY, [0.0, 0.0, 0.07], Z, 0.125, 0.06),
                         (BLUE, [0.0, 0.0, 0.195], Z, 0.015, 0.055), (GREY, [-0.425, 0.0, 0.075], Z, 0.12, 0.052)],
    "forearm_link" => [(GREY, [0.0, 0.0, 0.007], XBACK, 0.3922, 0.037), (BLUE, [0.0, 0.0, -0.05], Z, 0.115, 0.048),
                       (GREY, [-0.3922, 0.0, -0.04], Z, 0.12, 0.038)],
    "wrist_1_link" => [(GREY, [0.0, 0.0, -0.05], Z, 0.095, 0.038), (BLUE, [0.0, 0.0, 0.0], YBACK, 0.055, 0.037)],
    "wrist_2_link" => [(GREY, [0.0, 0.0, -0.045], Z, 0.09, 0.038), (BLUE, [0.0, 0.0, 0.0], Y, 0.055, 0.037)],
    "wrist_3_link" => [(GREY, [0.0, 0.0, -0.043], Z, 0.043, 0.037)],
]

# The importer's own cylinder becomes the first shape; the rest are added as visualizers.
function draw(line, shapes)
    color, start, direction, length, radius = first(shapes)
    return replace(line, r"r_visual = .*\)$" => "r_visual = $(start + direction * length / 2), " *
        "length_direction = $direction, length = $length, radius = $radius, color = $color)")
end
visualizer(name, (color, start, direction, length, radius)) =
    "$name = MultibodyComponents.CylinderVisualizer(r_shape = $start, length_direction = $direction, " *
    "length = $length, radius = $radius, color = $color)"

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
        occursin("URDFRevolute", l) ? replace(l, r"\)$" => ", axisflange = true, render = false)") : l
    end
    covers, cover_links = String[], String[]
    for (link, shapes) in SHAPES
        i = findfirst(startswith("$link ="), parts)
        parts[i] = draw(parts[i], shapes)
        for (n, shape) in enumerate(shapes[2:end])
            push!(covers, visualizer("$(link)_cover_$n", shape))
            push!(cover_links, "connect($link.frame_a, $(link)_cover_$n.frame_a)")
        end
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
        println(io, "  # Shapes for animations, without mass")
        foreach(p -> println(io, "  ", p), covers)
        println(io, "relations")
        for (i, j) in enumerate(JOINTS)
            println(io, "  initial $j.rev.phi = q0[$i]\n  initial $j.rev.w = 0.0")
        end
        println(io, "  connect(frame_base, base_turn.frame_a)\n  connect(base_turn.frame_b, base_link_inertia.frame_a)")
        foreach(l -> println(io, "  ", l), links)
        foreach(l -> println(io, "  ", l), cover_links)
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
