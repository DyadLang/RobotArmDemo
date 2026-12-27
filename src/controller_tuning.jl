# The Julia side of `ControllerTuning` in dyad/controller_tuning.dyad.
import ForwardDiff
using ADTypes: AutoFiniteDiff
using LinearAlgebra: Diagonal, diag
using OrdinaryDiffEqRosenbrock: Rodas5P

abstract type AbstractControllerTuningSpec <: AbstractAnalysisSpec end

"Settings of a `ControllerTuning` analysis. The fields are described in `dyad/controller_tuning.dyad`."
@kwdef struct ControllerTuningSpec{M} <: AbstractControllerTuningSpec
    name::Symbol = :ControllerTuning
    model::M
    overrides::Dict{SymbolicT, SymbolicT} = Dict{SymbolicT, SymbolicT}()
    __system::Union{Nothing, System} = nothing
    start::Float64 = 0.3
    stop::Float64 = 3.2
    step::Float64 = 0.02
    largest_change::Float64 = 2.0
    cost_of_change::Float64 = 1.0
    iterations::Int = 10
    abstol::Float64 = 1e-7
    reltol::Float64 = 1e-7
end

"""
Result of a `ControllerTuning` analysis. `before` and `after` hold the gains `Kp` and `Kd` and the
tracking error they give, `rms` and `largest`, in mm. `gradient_seconds` is the time to compute the
gradient for all gains once, on `threads` threads, and `simulation_seconds` the time to simulate
the move once, both without compiling.
"""
struct ControllerTuningSolution{G} <: AbstractAnalysisSolution
    spec::ControllerTuningSpec
    before::G
    after::G
    steps::Int
    gradient_seconds::Float64
    simulation_seconds::Float64
    threads::Int
end

Base.nameof(sol::ControllerTuningSolution) = sol.spec.name

"""
    tracking_misses(spec)

Returns the starting gains and a function that simulates the move and gives how far the box is from
its plan at every time that counts, in mm. The function takes the logarithm of the factor on each
gain, and derivatives can be taken through it.
"""
function tracking_misses(spec::ControllerTuningSpec)
    sys = DyadInterface.simplify_model(spec.model)
    prob = ODEProblem{true, SciMLBase.AutoSpecialize}(sys, spec.overrides, (0.0, spec.stop))
    gains = [collect(sys.Kp); collect(sys.Kd)]
    start = Float64.(getsym(prob, gains)(prob))
    set, miss_of = setsym_oop(prob, gains), getsym(prob, sys.miss)
    times = spec.start:spec.step:spec.stop
    function misses(x; abstol = spec.abstol, reltol = spec.reltol)
        u0, p = set(prob, start .* exp.(x))
        # The solver gets its own Jacobian from finite differences. Taking it with derivatives of
        # derivatives gives the same answer, but takes far longer to compile.
        sol = solve(SciMLBase.remake(prob; u0, p = deepcopy(p)), Rodas5P(autodiff = AutoFiniteDiff()); abstol, reltol, saveat = times, verbose = SciMLLogging.None())
        SciMLBase.successful_retcode(sol) || error("the move could not be simulated: $(sol.retcode)")
        return reduce(vcat, [1000 .* miss_of(ProblemState(; u = sol(t), p = sol.prob.p, t)) for t in times])
    end
    return start, misses
end

# The misses and their derivatives. One simulation per gain: that compiles much faster than one
# simulation that carries the derivatives for all of them, and the simulations run side by side.
function with_derivatives(misses, x)
    columns = Vector{Vector{ForwardDiff.Dual{:gain, Float64, 1}}}(undef, length(x))
    Threads.@threads :greedy for k in eachindex(x)
        columns[k] = misses([ForwardDiff.Dual{:gain}(x[i], Float64(i == k)) for i in eachindex(x)])
    end
    return ForwardDiff.value.(columns[1]), ForwardDiff.partials.(reduce(hcat, columns), 1)
end

function DyadInterface.run_analysis(spec::ControllerTuningSpec)
    start, misses = tracking_misses(spec)
    limit = log(spec.largest_change)
    cost(m, x) = sum(abs2, m) + spec.cost_of_change^2 * sum(abs2, x)
    distances(m) = [hypot(m[k], m[k + 1], m[k + 2]) for k in 1:3:length(m)]
    summary(m, x) = (Kp = (start .* exp.(x))[1:6], Kd = (start .* exp.(x))[7:12],
        rms = sqrt(sum(abs2, distances(m)) / (length(m) ÷ 3)), largest = maximum(distances(m)))

    x = zeros(length(start))
    misses(x)                               # compiles, so that the times below don't include it
    with_derivatives(misses, x)
    simulation_seconds = @elapsed misses(x)
    gradient_seconds = @elapsed (m, J) = with_derivatives(misses, x)
    before = summary(m, x)

    # Gauss-Newton steps, made shorter when one doesn't help, with the gains kept inside their limits
    damping, steps = 1e-2, 0
    for _ in 1:spec.iterations
        slope = J' * m + spec.cost_of_change^2 * x
        free = [!(x[i] <= -limit && slope[i] > 0 || x[i] >= limit && slope[i] < 0) for i in eachindex(x)]
        any(free) || break
        A = J[:, free]' * J[:, free] + spec.cost_of_change^2 * LinearAlgebra.I
        step = zeros(length(x))
        step[free] = -(A + damping * Diagonal(diag(A))) \ slope[free]
        x_new = clamp.(x + step, -limit, limit)
        m_new = misses(x_new)
        if cost(m_new, x_new) < cost(m, x)
            finished = cost(m, x) - cost(m_new, x_new) < 1e-3 * cost(m, x)
            x, steps, damping = x_new, steps + 1, damping / 5
            m, J = with_derivatives(misses, x)
            finished && break
        else
            damping *= 10
        end
    end
    return ControllerTuningSolution(spec, before, summary(m, x), steps, gradient_seconds, simulation_seconds, Threads.nthreads())
end

function Base.show(io::IO, ::MIME"text/plain", sol::ControllerTuningSolution)
    mm(x) = string(round(x; digits = 2), " mm")
    println(io, nameof(sol), ": ", sol.steps, " steps")
    for (label, r) in ("before" => sol.before, "after" => sol.after)
        println(io, label, ": tracking error ", mm(r.rms), " RMS, ", mm(r.largest), " at most; Kp ", round.(Int, r.Kp), ", Kd ", round.(r.Kd; digits = 1))
    end
    print(io, "gradient for ", length(sol.before.Kp) + length(sol.before.Kd), " gains: ", round(sol.gradient_seconds; digits = 1), " s on ", sol.threads,
        " threads; one simulation: ", round(sol.simulation_seconds; digits = 1), " s")
end

function DyadInterface.AnalysisSolutionMetadata(::ControllerTuningSolution)
    table = ArtifactMetadata(:Gains, ArtifactType.DataFrame, "Gains", "Gains of each joint before and after tuning")
    return AnalysisSolutionMetadata([table], Dict{Symbol, Vector{Symbol}}())
end

function DyadInterface.artifacts(sol::ControllerTuningSolution, name::Symbol)
    name == :Gains || error("Artifact $name not recognized!")
    return DataFrame(joint = 1:6, Kp_before = sol.before.Kp, Kp_after = sol.after.Kp, Kd_before = sol.before.Kd, Kd_after = sol.after.Kd)
end
