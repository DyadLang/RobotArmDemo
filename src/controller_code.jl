# The Julia side of `ControllerCode` in dyad/controller_code.dyad.
import SynchToolkit, SynchJulia, Clang_unified_jll

abstract type AbstractControllerCodeSpec <: AbstractAnalysisSpec end

"Settings of a `ControllerCode` analysis. The fields are described in `dyad/controller_code.dyad`."
@kwdef struct ControllerCodeSpec{M} <: AbstractControllerCodeSpec
    name::Symbol = :ControllerCode
    model::M
    overrides::Dict{SymbolicT, SymbolicT} = Dict{SymbolicT, SymbolicT}()
    __system::Union{Nothing, System} = nothing
    sample_time::Float64 = 1e-3
    inputs::Vector{String}
    outputs::Vector{String}
    folder::String = ""
end

"""
Result of a `ControllerCode` analysis: the `folder` with the C files, and the same C code compiled
and loaded. `run_controller(code, inputs...)` calls it once and returns its outputs. `parameters`
holds the gains and can be changed between calls.
"""
struct ControllerCodeSolution{E, P} <: AbstractAnalysisSolution
    spec::ControllerCodeSpec
    folder::String
    compiled::E
    parameters::P
end

Base.nameof(sol::ControllerCodeSolution) = sol.spec.name
run_controller(sol::ControllerCodeSolution, inputs...) = SynchJulia.step!(sol.compiled, inputs..., true, sol.parameters)

function DyadInterface.run_analysis(spec::ControllerCodeSpec)
    isempty(spec.overrides) || error("ControllerCode doesn't support overrides; set the parameters on the model")
    clock = ModelingToolkit.Clock(spec.sample_time)
    connector(name) = getproperty(ModelingToolkit.toggle_namespacing(spec.model, false), Symbol(name))
    first_input, others = Iterators.peel(spec.inputs)
    parameters = SynchToolkit.ParametersStruct(; arg_name = :parameters, struct_name = :Parameters)
    # The clock is given on the first input, and the others follow from it.
    inputs = [SynchToolkit.ClockedInput(connector(first_input); clock); [SynchToolkit.ClockedInput(connector(name)) for name in others];
              SynchToolkit.InputClock(clock); parameters]
    code = SynchToolkit.stkcompile(spec.model; inputs, outputs = [SynchToolkit.ClockedOutput(connector(name)) for name in spec.outputs])
    folder = isempty(spec.folder) ? mktempdir(; cleanup = false) : mkpath(spec.folder)
    SynchJulia.export_c(folder, SynchToolkit.node(code))
    return ControllerCodeSolution(spec, folder, SynchJulia.SynchExecutable(code; backend = :c), parameters(code))
end

function DyadInterface.AnalysisSolutionMetadata(::ControllerCodeSolution)
    folder = ArtifactMetadata(:Folder, ArtifactType.Native, "Folder", "Folder with the generated C files")
    return AnalysisSolutionMetadata([folder], Dict{Symbol, Vector{Symbol}}())
end

function DyadInterface.artifacts(sol::ControllerCodeSolution, name::Symbol)
    name == :Folder || error("Artifact $name not recognized!")
    return sol.folder
end
