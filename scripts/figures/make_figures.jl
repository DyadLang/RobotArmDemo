# Draws the pictures in the README. Needs a display.
#
#   julia +dyad-3.6.0 --project=scripts/figures -e "using Pkg; Pkg.instantiate()"
#   julia +dyad-3.6.0 --project=scripts/figures scripts/figures/make_figures.jl
using RobotArmDemo, GLMakie, MultibodyComponents
using DyadInterface: symbolic_container

const ASSETS = joinpath(@__DIR__, "..", "..", "assets")
GLMakie.activate!(visible = false)

# Distance of the 5 kg box from its planned position, in the three cases that explain the error
const CASES = [
    "no correction" => (Place5kg, "#257de0"),
    "payload known,\ngear twist ignored" => (Place5kgPayloadOnly, "#e0631b"),
    "corrected" => (Place5kgCorrected, "#0fa57a"),
]

function error_figure()
    ink, quiet = "#191919", "#666666"
    fig = Figure(size = (900, 440), backgroundcolor = :white, fontsize = 15)
    ax = Axis(fig[1, 1]; title = "Distance of the 5 kg box from its planned position", titlealign = :left, titlecolor = ink,
        xlabel = "Time, s", ylabel = "mm", xlabelcolor = quiet, ylabelcolor = quiet, xticklabelcolor = quiet, yticklabelcolor = quiet,
        xgridvisible = false, ygridcolor = "#e7e7e7", topspinevisible = false, rightspinevisible = false, leftspinevisible = false,
        yticksvisible = false, xticks = 0:0.5:3.5, limits = (0, 4.3, 0, 9))
    vlines!(ax, 3.2; color = quiet, linewidth = 1.5, linestyle = :dash)
    text!(ax, 3.17, 8.9; text = "placement measured, 3.2 s", color = quiet, align = (:right, :top))
    for (label, (analysis, color)) in CASES
        result = analysis()
        times = 0:0.005:3.5
        distance = result.sol(times, idxs = symbolic_container(result).error).u
        lines!(ax, times, distance; color, linewidth = 2)
        text!(ax, 3.55, distance[end]; text = label, color = ink, align = (:left, :center))
    end
    return fig
end

function arm_picture()
    model = RigidPickPlace(; name = :cell)
    result = Place500gCorrected()
    fig, _ = MultibodyComponents.render(model, result.sol, 1.5; x = 1.15, y = -0.95, z = 0.75, lookat = [0.12, 0.0, 0.3], up = [0, 0, 1], size = (1000, 1040))
    image = Makie.colorbuffer(fig)[1:940, :]           # leaves out the time slider
    drawn = findall(!=(image[1, 1]), image)
    rows, columns = extrema(first.(Tuple.(drawn))), extrema(last.(Tuple.(drawn)))
    return image[max(1, rows[1] - 20):min(end, rows[2] + 20), max(1, columns[1] - 20):min(end, columns[2] + 20)]
end

save(joinpath(ASSETS, "placement_error.png"), error_figure(); px_per_unit = 2)
save(joinpath(ASSETS, "arm.png"), arm_picture())
