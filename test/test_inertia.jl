@testset "Masses and inertias match the URDF" begin
    r = RobotArmDemo.TestArmReleaseTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    q0 = r.sol(0.0, idxs = angles(m.arm))
    # From rest, M(q) * acceleration = -gravity torque
    expected = -(mass_matrix(REF, q0) \ gravity_torque(REF, q0, G))
    h = 1e-3
    measured = (4 .* r.sol(h, idxs = speeds(m.arm)) .- r.sol(2h, idxs = speeds(m.arm))) ./ 2h
    println("  acceleration at release, model: ", round.(measured, digits = 4))
    println("  acceleration at release, URDF:  ", round.(expected, digits = 4))
    @test measured ≈ expected rtol = 1e-4
end
