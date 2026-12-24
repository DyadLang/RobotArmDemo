# Rigid-body mechanics of a serial arm straight from its URDF, as an independent reference.
using LightXML

numbers(e, name, default) = parse.(Float64, split(e === nothing || attribute(e, name) === nothing ? default : attribute(e, name)))
Rx(a) = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)]
Ry(a) = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)]
Rz(a) = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1]
function pose(e)
    x = numbers(e, "xyz", "0 0 0"); a = numbers(e, "rpy", "0 0 0")
    return [Rz(a[3])*Ry(a[2])*Rx(a[1]) x; 0 0 0 1]
end

# The joints from base_link to tool0 in order, each with the link it carries.
function read_urdf(path; base = "base_link", tool = "tool0")
    robot = LightXML.root(parse_file(path))
    links = Dict(attribute(l, "name") => l for l in robot["link"])
    by_child = Dict(attribute(find_element(j, "child"), "link") => j for j in robot["joint"])
    chain = []
    child = tool
    while child != base
        j = by_child[child]
        inertial = find_element(links[child], "inertial")
        body = inertial === nothing ? nothing : begin
            T = pose(find_element(inertial, "origin"))
            v(n) = parse(Float64, attribute(find_element(inertial, "inertia"), n))
            Ic = [v("ixx") v("ixy") v("ixz"); v("ixy") v("iyy") v("iyz"); v("ixz") v("iyz") v("izz")]
            R = T[1:3, 1:3]
            (m = parse(Float64, attribute(find_element(inertial, "mass"), "value")), c = T[1:3, 4], I = R * Ic * R')
        end
        pushfirst!(chain, (T = pose(find_element(j, "origin")), moves = attribute(j, "type") == "revolute",
                           axis = numbers(find_element(j, "axis"), "xyz", "1 0 0"), body = body))
        child = attribute(find_element(j, "parent"), "link")
    end
    return chain
end

# World axis and position of each moving joint, each body placed in the world, and the tool pose.
function walk(chain, q)
    T = Matrix(1.0I, 4, 4); axes = []; bodies = []; i = 0
    for link in chain
        T = T * link.T
        if link.moves
            i += 1
            push!(axes, (z = T[1:3, 1:3] * link.axis, p = T[1:3, 4]))
            @assert link.axis == [0, 0, 1]
            T = T * [Rz(q[i]) zeros(3); 0 0 0 1]
        end
        if link.body !== nothing
            R = T[1:3, 1:3]
            push!(bodies, (m = link.body.m, c = T[1:3, 4] + R * link.body.c, I = R * link.body.I * R', joints = i))
        end
    end
    return axes, bodies, T
end

tool_pose(chain, q) = walk(chain, q)[3]

# Torque each joint must supply to hold the arm still, gravity along -z.
function gravity_torque(chain, q, g)
    axes, bodies, _ = walk(chain, q)
    return [sum(b.m * g * dot(a.z, cross(b.c - a.p, [0, 0, 1])) for b in bodies if b.joints >= i; init = 0.0)
            for (i, a) in enumerate(axes)]
end

function mass_matrix(chain, q)
    axes, bodies, _ = walk(chain, q)
    M = zeros(length(axes), length(axes))
    for b in bodies
        Jv = zeros(3, length(axes)); Jw = zeros(3, length(axes))
        for i in 1:b.joints
            Jv[:, i] = cross(axes[i].z, b.c - axes[i].p); Jw[:, i] = axes[i].z
        end
        M += b.m * Jv' * Jv + Jw' * b.I * Jw
    end
    return M
end
