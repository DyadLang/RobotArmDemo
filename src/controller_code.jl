# The Julia side of `ControllerCode` in dyad/controller_code.dyad.
import SynchToolkit, SynchJulia, Clang_unified_jll
using ConstructionBase: setproperties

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
and loaded. `parameters.h` in the folder holds the gains. `run_controller(code, inputs...)` calls it once and returns its outputs. `parameters`
holds the same gains for these calls, and can be changed between them.
"""
struct ControllerCodeSolution{E, P} <: AbstractAnalysisSolution
    spec::ControllerCodeSpec
    folder::String
    compiled::E
    parameters::P
end

Base.nameof(sol::ControllerCodeSolution) = sol.spec.name
run_controller(sol::ControllerCodeSolution, inputs...) = SynchJulia.step!(sol.compiled, inputs..., true, sol.parameters)

# A C header with the values of the model's parameters, in the order of the generated `Parameters`.
function write_parameters(folder, parameters)
    c_value(x::Number) = repr(Float64(x))
    c_value(x) = string("{{{", join(c_value.(x), ", "), "}}}")
    names = replace.(string.(fieldnames(typeof(parameters))), "₊" => ".")
    rows = ["    $(c_value(getfield(parameters, i))), /* $name */" for (i, name) in enumerate(names)]
    write(joinpath(folder, "parameters.h"), """
    /* Parameters of the controller. Copy them and pass a pointer to the copy to the step function. */
    #include "top.h"
    static const Parameters default_parameters = {
    $(join(rows, "\n"))
    };
    """)
end

function DyadInterface.run_analysis(spec::ControllerCodeSpec)
    # The analysis passes the values it sets on the model separately
    model = setproperties(spec.model, (; initial_conditions = merge(ModelingToolkit.initial_conditions(spec.model), spec.overrides)))
    clock = ModelingToolkit.Clock(spec.sample_time)
    connector(name) = getproperty(ModelingToolkit.toggle_namespacing(model, false), Symbol(name))
    first_input, others = Iterators.peel(spec.inputs)
    parameters = SynchToolkit.ParametersStruct(; arg_name = :parameters, struct_name = :Parameters)
    # The clock is given on the first input, and the others follow from it.
    inputs = [SynchToolkit.ClockedInput(connector(first_input); clock); [SynchToolkit.ClockedInput(connector(name)) for name in others];
              SynchToolkit.InputClock(clock); parameters]
    code = SynchToolkit.stkcompile(model; inputs, outputs = [SynchToolkit.ClockedOutput(connector(name)) for name in spec.outputs])
    folder = isempty(spec.folder) ? mktempdir(; cleanup = false) : mkpath(spec.folder)
    SynchJulia.export_c(folder, SynchToolkit.node(code))
    values = parameters(code)
    write_parameters(folder, values)
    return ControllerCodeSolution(spec, folder, SynchJulia.SynchExecutable(code; backend = :c), values)
end

function DyadInterface.AnalysisSolutionMetadata(::ControllerCodeSolution)
    folder = ArtifactMetadata(:Folder, ArtifactType.Native, "Folder", "Folder with the generated C files")
    return AnalysisSolutionMetadata([folder], Dict{Symbol, Vector{Symbol}}())
end

function DyadInterface.artifacts(sol::ControllerCodeSolution, name::Symbol)
    name == :Folder || error("Artifact $name not recognized!")
    return sol.folder
end
