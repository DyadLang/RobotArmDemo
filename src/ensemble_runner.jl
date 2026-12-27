# The Julia side of `EnsembleRunner` in dyad/ensemble_runner.dyad.
import DyadInterface
using DyadInterface: AbstractAnalysisSpec, AbstractAnalysisSolution, ArtifactMetadata, ArtifactType, AnalysisSolutionMetadata
using DataFrames: DataFrame
using ModelingToolkit: ModelingToolkit, ODEProblem, System, SymbolicT
using OrdinaryDiffEqDefault: DefaultImplicitODEAlgorithm
using Random: Xoshiro
using SciMLBase: SciMLBase, solve
import SciMLLogging
using Statistics: quantile
using SymbolicIndexingInterface: ProblemState, getsym, setsym_oop

abstract type AbstractEnsembleRunnerSpec <: AbstractAnalysisSpec end

"Settings of an [`EnsembleRunner`]. The fields are described in `dyad/ensemble_runner.dyad`."
@kwdef struct EnsembleRunnerSpec{M} <: AbstractEnsembleRunnerSpec
    name::Symbol = :EnsembleRunner
    model::M
    overrides::Dict{SymbolicT, SymbolicT} = Dict{SymbolicT, SymbolicT}()
    __system::Union{Nothing, System} = nothing
    runs::Int = 1000
    seed::Int = 62
    payload_min::Float64 = 0.0
    payload_max::Float64 = 5.0
    friction_spread::Float64 = 0.3
    jitter::Float64 = 5e-3
    tell_payload::Bool = true
    t_end::Float64 = 2.7
    settle::Float64 = 0.5
    limit::Float64 = 2.0
    abstol::Float64 = 1e-7
    reltol::Float64 = 1e-7
end

"""
Result of an [`EnsembleRunner`]. `runs` has one row per run: what was drawn (`payload` in kg, the
`friction` scale of each joint, how `late` each move started in s), whether the run was `solved`,
the `placement` error and the largest `tracking` error in mm. A run that wasn't solved has `NaN`
errors. `seconds` is the time all runs took together on `threads` threads, without compiling.
"""
struct EnsembleRunnerSolution <: AbstractAnalysisSolution
    spec::EnsembleRunnerSpec
    runs::DataFrame
    seconds::Float64
    threads::Int
end

Base.nameof(sol::EnsembleRunnerSolution) = sol.spec.name
"Number of runs the solver didn't finish."
failed_runs(sol::EnsembleRunnerSolution) = count(!, sol.runs.solved)
"Number of solved runs that placed the box further away than the limit."
missed_runs(sol::EnsembleRunnerSolution) = count(>(sol.spec.limit), sol.runs.placement)
runs_per_hour(sol::EnsembleRunnerSolution) = 3600 * length(sol.runs.solved) / sol.seconds

# The random draws of every run, made before any run starts so that they don't depend on the
# number of threads.
function draw_runs(spec)
    rng = Xoshiro(spec.seed)
    spread(width) = width * (2rand(rng) - 1)
    return [(payload = spec.payload_min + (spec.payload_max - spec.payload_min) * rand(rng),
             friction = [1 + spread(spec.friction_spread) for _ in 1:6],
             late = [spread(spec.jitter) for _ in 1:3]) for _ in 1:spec.runs]
end

function DyadInterface.run_analysis(spec::EnsembleRunnerSpec)
    sys = DyadInterface.simplify_model(spec.model)
    t_last = spec.t_end + spec.jitter + spec.settle
    prob = ODEProblem{true, SciMLBase.AutoSpecialize}(sys, spec.overrides, (0.0, t_last))
    told = spec.tell_payload ? [sys.payload_told] : []
    set = setsym_oop(prob, [sys.payload; told; collect(sys.friction_scale); collect(sys.late)])
    error_of = getsym(prob, sys.error)

    function run(draw)
        told = spec.tell_payload ? [draw.payload] : Float64[]
        u0, p = set(prob, [draw.payload; told; draw.friction; draw.late])
        # The parameters hold scratch space for the model's equations. Runs on different threads
        # would overwrite each other's, so each run gets its own copy.
        # Failed runs are counted below. Unless it is silent, the solver would also look for
        # the cause of each failure in the equations, which takes many minutes for this model.
        sol = solve(SciMLBase.remake(prob; u0, p = deepcopy(p)), DefaultImplicitODEAlgorithm(); spec.abstol, spec.reltol, verbose = SciMLLogging.None())
        error_at(t) = error_of(ProblemState(; u = sol(t), p = sol.prob.p, t))
        SciMLBase.successful_retcode(sol) || return (solved = false, placement = NaN, tracking = NaN)
        t_place = spec.t_end + draw.late[end] + spec.settle
        return (solved = true, placement = error_at(t_place), tracking = maximum(error_at, 0.0:0.005:t_place))
    end

    draws = draw_runs(spec)
    run(first(draws))                       # compiles everything, so that `seconds` doesn't include it
    results = Vector{NamedTuple{(:solved, :placement, :tracking), Tuple{Bool, Float64, Float64}}}(undef, spec.runs)
    seconds = @elapsed Threads.@threads :greedy for i in eachindex(draws)
        results[i] = run(draws[i])
    end
    return EnsembleRunnerSolution(spec, hcat(DataFrame(draws), DataFrame(results)), seconds, Threads.nthreads())
end

function Base.show(io::IO, ::MIME"text/plain", sol::EnsembleRunnerSolution)
    solved = sol.runs[sol.runs.solved, :]
    spread(x) = join((string(name, " ", round(quantile(x, q); digits = 2)) for (name, q) in ("median" => 0.5, "95 %" => 0.95, "largest" => 1.0)), ", ")
    println(io, nameof(sol), ": ", sol.spec.runs, " runs, ", failed_runs(sol), " failed")
    if !isempty(solved)
        println(io, "placement error, mm: ", spread(solved.placement), "; ", missed_runs(sol), " runs above ", sol.spec.limit)
        println(io, "largest tracking error, mm: ", spread(solved.tracking))
    end
    print(io, round(Int, runs_per_hour(sol)), " runs per hour on ", sol.threads, " threads")
end

function DyadInterface.AnalysisSolutionMetadata(sol::EnsembleRunnerSolution)
    table = ArtifactMetadata(:Runs, ArtifactType.DataFrame, "Runs", "What was drawn for each run, and its errors in mm")
    return AnalysisSolutionMetadata([table], Dict{Symbol, Vector{Symbol}}())
end

function DyadInterface.artifacts(sol::EnsembleRunnerSolution, name::Symbol)
    name == :Runs || error("Artifact $name not recognized!")
    return sol.runs
end
