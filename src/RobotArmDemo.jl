module RobotArmDemo

using LinearAlgebra

include("ensemble_runner.jl")
export EnsembleRunnerSolution, failed_runs, missed_runs, runs_per_hour

include("../generated/module.jl")

end # module RobotArmDemo
