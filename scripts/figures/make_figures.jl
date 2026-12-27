# Draws the pictures in the README. Needs a display.
#
#   julia +dyad-3.6.0 --project=scripts/figures -e "using Pkg; Pkg.instantiate()"
#   julia +dyad-3.6.0 --project=scripts/figures scripts/figures/make_figures.jl
#
# Name the pictures to draw only some of them, for example `make_figures.jl cell`. The model
# diagram comes from `dyad render RobotArmDemo.PickPlaceCell > assets/cell_diagram.svg`.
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

const INK, QUIET = "#191919", "#666666"

function error_figure()
    ink, quiet = INK, QUIET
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

# Placement error of every run of the two ensembles, against its payload
function ensemble_figure()
    fig = Figure(size = (900, 440), backgroundcolor = :white, fontsize = 15)
    ax = Axis(fig[1, 1]; title = "Placement error of 1000 randomized moves, with and without the correction", titlealign = :left, titlecolor = INK,
        xlabel = "Payload, kg", ylabel = "mm", xlabelcolor = QUIET, ylabelcolor = QUIET, xticklabelcolor = QUIET, yticklabelcolor = QUIET,
        xgridvisible = false, ygridcolor = "#e7e7e7", topspinevisible = false, rightspinevisible = false, leftspinevisible = false,
        yticksvisible = false, xticks = 0:5, limits = (0, 6, 0, 6))
    hlines!(ax, 2.0; color = QUIET, linewidth = 1.5, linestyle = :dash)
    text!(ax, 5.95, 2.08; text = "limit, 2 mm", color = QUIET, align = (:right, :bottom))
    for (label, analysis, color) in (("no correction", PlacementEnsembleUncorrected, "#257de0"), ("corrected", PlacementEnsemble, "#0fa57a"))
        runs = analysis().runs
        scatter!(ax, runs.payload, runs.placement; color = (color, 0.55), markersize = 6, strokewidth = 0)
        heaviest = argmax(runs.payload)
        text!(ax, 5.08, runs.placement[heaviest]; text = label, color = INK, align = (:left, :center))
    end
    return fig
end

# The model drawn at one moment of a run, cropped to what was drawn
function picture(model, result, t; camera...)
    fig, _ = MultibodyComponents.render(model, result.sol, t; up = [0, 0, 1], size = (1000, 1040), camera...)
    image = Makie.colorbuffer(fig)[1:940, :]           # leaves out the time slider
    drawn = findall(!=(image[1, 1]), image)
    rows, columns = extrema(first.(Tuple.(drawn))), extrema(last.(Tuple.(drawn)))
    return image[max(1, rows[1] - 20):min(end, rows[2] + 20), max(1, columns[1] - 20):min(end, columns[2] + 20)]
end

cell_picture() = picture(PickPlaceCell(; name = :cell), PickAndPlace(), 2.55; x = 1.35, y = 0.75, z = 0.62, lookat = [0.25, 0.02, 0.25])

const PICTURES = Dict(
    "placement_error" => (error_figure, (; px_per_unit = 2)),
    "ensemble" => (ensemble_figure, (; px_per_unit = 2)),
    "cell" => (cell_picture, (;)),
)
for name in (isempty(ARGS) ? keys(PICTURES) : ARGS)
    draw, options = PICTURES[name]
    save(joinpath(ASSETS, "$name.png"), draw(); options...)
end
