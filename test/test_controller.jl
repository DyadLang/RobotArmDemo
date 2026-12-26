@testset "The controller knows the arm" begin
    r = RobotArmDemo.Place5kgCorrected(stop = 7.0)
    sol, m = r.sol, symbolic_container(r)
    @test SciMLBase.successful_retcode(sol)
    # The error is measured half a second after the last move ends
    @test sol.ps[m.reference.t_move[4]] + sol.ps[m.reference.duration[4]] + 0.5 ≈ T_MEASURE
    # Its holding torque and tool position match the independent calculation from the URDF
    for t in (0.0, 0.6, 1.5, 2.4, 3.2)
        q = sol(t, idxs = [m.controller.q_ref[i] for i in 1:6])
        @test sol(t, idxs = [m.controller.statics.tau[i] for i in 1:6]) ≈ gravity_torque(with_payload(REF, 5.0), q, G) atol = 1e-6
        tool = tool_pose(REF, q) * [0, 0, 0.12, 1]
        @test sol(t, idxs = [m.controller.statics.position[i] for i in 1:3]) ≈ tool[1:3] atol = 1e-8
    end
    # The arm starts on its plan
    @test sol(0.0, idxs = angles(m.robot.arm)) ≈ sol(0.0, idxs = [m.controller.q_ref[i] for i in 1:6]) atol = 1e-9
    # The last waypoint puts the box exactly at the place position
    @test sol(T_MEASURE, idxs = [m.controller.statics.position[i] for i in 1:3]) ≈ PLACE atol = 1e-7
    # `error` is the distance of the real box from there
    box = sol(T_MEASURE, idxs = [m.box.frame_a.r_0[i] for i in 1:3])
    @test sol(T_MEASURE, idxs = m.error) ≈ 1000norm(box - PLACE) atol = 1e-3
    # The flexible gears ring for a few seconds. After that the joints carry exactly the
    # weight of the arm and the payload.
    q = sol(7.0, idxs = angles(m.robot.arm))
    @test sol(7.0, idxs = joint_torques(m.robot.arm)) ≈ gravity_torque(with_payload(REF, 5.0), q, G) atol = 1e-3
end
