module RobotArmDemo

using LinearAlgebra

include("ensemble_runner.jl")
include("controller_code.jl")
export EnsembleRunnerSolution, failed_runs, missed_runs, runs_per_hour, run_controller

include("../generated/module.jl")

end # module RobotArmDemo
