@testset "The arm moves and holds" begin
    r = RobotArmDemo.TestArmMoveTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    q = r.sol(5.0, idxs = angles(m))
    target = [0.8, -1.2, 1.4, -1.7708, -1.5708, 0.8]
    tau = r.sol(5.0, idxs = [m.controller.tau[i] for i in 1:6])
    @test norm(r.sol(5.0, idxs = speeds(m))) < 1e-4
    # Holding still, the motors carry exactly the weight of the arm
    @test tau ≈ gravity_torque(REF, q, G) atol = 1e-2
    # The tool is where the URDF says it is, during the move and at the end
    for t in (0.0, 1.2, 5.0)
        qt = r.sol(t, idxs = angles(m))
        tool = r.sol(t, idxs = [m.arm.frame_tool.r_0[i] for i in 1:3])
        @test tool ≈ tool_pose(REF, qt)[1:3, 4] atol = 1e-6
        R = [r.sol(t, idxs = m.arm.frame_tool.R[i, j]) for i in 1:3, j in 1:3]
        @test R' ≈ tool_pose(REF, qt)[1:3, 1:3] atol = 1e-6
    end
    miss = norm(tool_pose(REF, q)[1:3, 4] - tool_pose(REF, target)[1:3, 4])
    println("  tool misses its target by ", round(1000miss, digits = 2), " mm without gravity compensation")
end
