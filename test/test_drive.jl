# Expected values are worked out by hand from the drive's parameters:
# twist = torque / stiffness, and steady speed = (torque - Coulomb friction) / viscous friction.
@testset "The gear winds up by torque / stiffness" begin
    r = RobotArmDemo.TestDriveTwistTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    @test r.sol(2.0, idxs = m.large.twist) ≈ 20 / 25.0e3 rtol = 1e-4
    @test r.sol(2.0, idxs = m.wrist.twist) ≈ 20 / 6.0e3 rtol = 1e-4
    # The joint is locked at zero. The encoder sees the motor, which is off by the twist.
    @test r.sol(2.0, idxs = m.large.q_motor) ≈ 20 / 25.0e3 rtol = 1e-4
    @test r.sol(2.0, idxs = m.wrist.q_motor) ≈ 20 / 6.0e3 rtol = 1e-4
    println("  twist at 20 N.m: large ", round(1e3r.sol(2.0, idxs = m.large.twist), digits = 4), " mrad, wrist ",
            round(1e3r.sol(2.0, idxs = m.wrist.twist), digits = 4), " mrad")
end

@testset "Friction holds the joint, then limits its speed" begin
    r = RobotArmDemo.TestDriveFrictionTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    @test r.sol(20.0, idxs = m.load_turning.w) ≈ (4.5 - 3.0) / 1.5 rtol = 1e-3
    @test abs(r.sol(20.0, idxs = m.load_stuck.w)) < 1e-5
    # The torque above friction speeds up the load and the rotor until viscous friction balances
    # it. Behind a 100:1 gear the rotor's 1e-4 kg.m^2 feels like 1 kg.m^2.
    inertia = 1.0 + 100^2 * 1.0e-4
    @test r.sol(0.5, idxs = m.load_turning.w) ≈ (4.5 - 3.0) / 1.5 * (1 - exp(-1.5 * 0.5 / inertia)) rtol = 1e-3
    @test r.sol(20.0, idxs = m.load_wrist.w) ≈ -(1.5 - 1.0) / 0.5 rtol = 1e-3
    println("  steady speed at 4.5 N.m: ", round(r.sol(20.0, idxs = m.load_turning.w), digits = 5),
            " rad/s; creep at 2.4 N.m: ", round(1e3r.sol(20.0, idxs = m.load_stuck.w), digits = 4), " mrad/s")
end

@testset "The torque stops at the limit" begin
    r = RobotArmDemo.TestDriveLimitTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    @test r.sol(2.0, idxs = m.large.elasticity.tau) ≈ -150 rtol = 1e-4
    @test r.sol(2.0, idxs = m.wrist.elasticity.tau) ≈ -28 rtol = 1e-4
    @test r.sol(2.0, idxs = m.large_backwards.elasticity.tau) ≈ 150 rtol = 1e-4
end
