# Writes dyad/ur5e_arm.dyad and dyad/ur5e_statics.dyad from urdf/ur5e.urdf with
# MultibodyComponents' URDF importer.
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
#
# The second file is the controller's own picture of the arm: the gravity torque and the tool
# position worked out from the joint angles, with the same numbers as the arm.
using LinearAlgebra, MultibodyComponents, LightXML, Graphs, MetaGraphsNext, JuliaFormatter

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

# Reads a number or a vector back from a line written by the importer.
function value(line, name)
    text = match(Regex("[(, ]$name = (\\[[^]]*\\]|[^,)]*)"), line)[1]
    return text[1] == '[' ? parse.(Float64, split(text[2:end-1], ",")) : parse(Float64, text)
end
function rotation(n, a)
    K = [0 -n[3] n[2]; n[3] 0 -n[1]; -n[2] n[1] 0] / norm(n)
    return round.(I + sin(a) * K + (1 - cos(a)) * K^2; digits = 14)
end
dyad(M::AbstractMatrix) = "[" * join([dyad(M[i, :]) for i in axes(M, 1)], ", ") * "]"
dyad(v::AbstractVector) = "[" * join(v .+ 0.0, ", ") * "]"

function write_statics(parts; out = joinpath(ROOT, "dyad", "ur5e_statics.dyad"))
    line(name) = parts[findfirst(startswith("$name ="), parts)]
    links = line.(["shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"])
    joints = line.(JOINTS)
    open(out, "w") do io
        print(io, """
        # Written by scripts/import_urdf.jl from urdf/ur5e.urdf. Change those, not this file.

        \"\"\"
        What the controller knows about the arm: the gravity torque on each joint, and where the
        payload would be if the arm were rigid.

        It works out where the links are from the joint angles `q`, then adds up the weight that
        each joint carries. The payload counts as a point mass on the tool axis, `payload_offset`
        in front of the flange. The base must be upright. It has no memory, only equations.
        \"\"\"
        component UR5eStatics@[input clk]
          "Joint angles, rad"
          q = [RealInput@[clk]() for i in 1:6] {^q}
          "Payload mass, kg"
          payload = RealInput@[clk]() {^payload}
          "Torque each joint needs to hold the arm and payload still, N.m"
          tau = [RealOutput@[clk]() for i in 1:6] {^tau}
          "Position of the payload from the arm's base, m"
          position = [RealOutput@[clk]() for i in 1:3] {^position}
          "Distance from the tool flange to the payload's centre of mass"
          parameter payload_offset::Length = 0.12
          "Gravity"
          parameter g::Acceleration = 9.80665
        """)
        for i in 1:6
            println(io, "  variable R$i::Real[3, 3]\n  variable p$i::Real[3]\n  variable moment$i::Real[3]")
        end
        println(io, "relations\n  # Orientation and position of each link's frame, from the base outwards")
        base = rotation([0, 0, 1], 3.141592653589793)
        for i in 1:6
            A = rotation(value(joints[i], "n"), value(joints[i], "angle")); r = value(joints[i], "r")
            turn = "[[cos(q[$i]), -sin(q[$i]), 0.0], [sin(q[$i]), cos(q[$i]), 0.0], [0.0, 0.0, 1.0]]"
            if i == 1
                println(io, "  p1 = $(dyad(round.(base * r; digits = 14)))\n  R1 = $(dyad(round.(base * A; digits = 14))) * $turn")
            else
                println(io, "  p$i = p$(i-1) + R$(i-1) * $(dyad(r))\n  R$i = R$(i-1) * $(dyad(A)) * $turn")
            end
        end
        println(io, "  position = p6 + R6 * [0.0, 0.0, payload_offset]")
        println(io, "  # Mass times position of everything a joint carries, from the tool inwards")
        println(io, "  moment6 = $(value(links[6], "m")) * (p6 + R6 * $(dyad(value(links[6], "r_cm")))) + payload * position")
        for i in 5:-1:1
            println(io, "  moment$i = moment$(i+1) + $(value(links[i], "m")) * (p$i + R$i * $(dyad(value(links[i], "r_cm"))))")
        end
        println(io, "  # The part of the weight's moment about each joint's own axis")
        for i in 1:6
            carried = "($(round(sum(value(links[j], "m") for j in i:6), digits = 6)) + payload)"
            println(io, "  tau[$i] = g * (R$i[1, 3] * (moment$i[2] - $carried * p$i[2]) - R$i[2, 3] * (moment$i[1] - $carried * p$i[1]))")
        end
        print(io, """
        metadata {
          "Dyad": {"icons": {"default": "dyad://RobotArmDemo/UR5eStatics.svg"}, "labels": [{"label": "\$(instance)", "layer": "icon", "x": 500, "y": 1110, "rot": 0}]},
          "_links": {
            "q": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": -50, "y1": 250, "x2": 50, "y2": 350, "rot": 0}, "diagram": {"iconName": "default", "x1": -50, "y1": 250, "x2": 50, "y2": 350, "rot": 0}}}},
            "payload": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": -50, "y1": 650, "x2": 50, "y2": 750, "rot": 0}, "diagram": {"iconName": "default", "x1": -50, "y1": 650, "x2": 50, "y2": 750, "rot": 0}}}},
            "tau": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": 950, "y1": 250, "x2": 1050, "y2": 350, "rot": 0}, "diagram": {"iconName": "default", "x1": 950, "y1": 250, "x2": 1050, "y2": 350, "rot": 0}}}},
            "position": {"Dyad": {"placement": {"icon": {"iconName": "default", "x1": 950, "y1": 650, "x2": 1050, "y2": 750, "rot": 0}, "diagram": {"iconName": "default", "x1": 950, "y1": 650, "x2": 1050, "y2": 750, "rot": 0}}}}
          }
        }
        end
        """)
    end
    return out
end

function import_arm(; urdf = joinpath(ROOT, "urdf", "ur5e.urdf"), out = joinpath(ROOT, "dyad", "ur5e_arm.dyad"))
    lines = strip.(split(urdf2dyad(chain_only(urdf)), '\n'))
    parts = filter(l -> occursin(" = MultibodyComponents.", l) && !startswith(l, "world"), lines)
    parts = map(parts) do l
        occursin("URDFRevolute", l) ? replace(l, r"\)$" => ", axisflange = true, render = false)") : l
    end
    statics = write_statics(parts)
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
    return (out, statics)
end

abspath(PROGRAM_FILE) == @__FILE__() && println("wrote ", join(import_arm(), " and "))
