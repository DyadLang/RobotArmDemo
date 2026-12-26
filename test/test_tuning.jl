@testset "Tuning the gains with gradients" begin
    tuning = RobotArmDemo.TuneGains5kg()
    show(stdout, MIME"text/plain"(), tuning); println()
    @test tuning.after.rms < 0.75 * tuning.before.rms
    @test tuning.after.largest < tuning.before.largest
    @test all(0.499 .<= tuning.after.Kp ./ tuning.before.Kp .<= 2.001)
    @test all(0.499 .<= tuning.after.Kd ./ tuning.before.Kd .<= 2.001)

    # The gradient through the model agrees with finite differences
    start, misses = RobotArmDemo.tracking_misses(tuning.spec)
    x = zeros(12)
    _, J = RobotArmDemo.with_derivatives(misses, x)
    for k in (2, 5, 8, 11)
        h = [1e-3 * (i == k) for i in 1:12]
        differences = (misses(h; abstol = 1e-9, reltol = 1e-9) - misses(-h; abstol = 1e-9, reltol = 1e-9)) / 2e-3
        @test J[:, k] ≈ differences rtol = 1e-3
    end
end
