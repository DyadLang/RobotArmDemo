# A small ensemble, enough to check the bookkeeping. The 1000 runs in the README come from the
# same two analyses with their default settings.
@testset "Randomized runs" begin
    ensemble = RobotArmDemo.PlacementEnsemble(runs = 12)
    show(stdout, MIME"text/plain"(), ensemble); println()
    runs = ensemble.runs
    @test size(runs, 1) == 12
    @test failed_runs(ensemble) == count(!, runs.solved) == 0
    # With the correction on, every run places the box within the limit
    @test missed_runs(ensemble) == 0
    @test maximum(runs.placement) <= PLACEMENT_LIMIT
    # The draws stay inside their ranges, and differ from run to run and joint to joint
    @test all(0 .<= runs.payload .<= 5)
    @test all(f -> all(0.7 .<= f .<= 1.3), runs.friction)
    @test all(l -> all(abs.(l) .<= 5e-3), runs.late)
    @test allunique(runs.payload) && allunique(reduce(vcat, runs.friction))
    # The same seed gives the same runs, and another seed gives others
    draws(; kw...) = RobotArmDemo.draw_runs(RobotArmDemo.EnsembleRunnerSpec(; model = nothing, runs = 12, kw...))
    @test [d.payload for d in draws()] == runs.payload
    @test [d.payload for d in draws(seed = 1)] != runs.payload

    # Runs that share the computer don't disturb each other: a run on its own gives the same error
    i = argmax(runs.payload)
    late, m, payload = runs.late[i], runs.friction[i], runs.payload[i]
    alone = TransientAnalysis(; name = :alone, stop = 3.205, abstol = 1e-7, reltol = 1e-7, model = RigidPickPlace(; name = :model, payload, payload_told = payload, correction = 1.0, friction_scale = m, late))
    @test runs.placement[i] ≈ alone.sol(2.7 + late[3] + 0.5, idxs = symbolic_container(alone).error) rtol = 1e-3
    t_place = 2.7 + late[3] + 0.5
    @test runs.tracking[i] ≈ maximum(alone.sol(0:0.005:t_place, idxs = symbolic_container(alone).error).u) rtol = 1e-4

    # Runs that can't be solved are counted as failed, and not as misses
    broken = RobotArmDemo.PlacementEnsemble(runs = 2, payload_min = -50.0, payload_max = -40.0)
    @test failed_runs(broken) == 2
    @test missed_runs(broken) == 0

    # The same draws without the correction, and with a controller that isn't told the payload
    uncorrected = RobotArmDemo.PlacementEnsembleUncorrected(runs = 12)
    @test uncorrected.runs.payload == runs.payload
    @test all(uncorrected.runs.placement .> runs.placement)
    not_told = RobotArmDemo.PlacementEnsemble(runs = 12, tell_payload = false)
    @test not_told.runs.placement[i] > 5 * runs.placement[i]
end
