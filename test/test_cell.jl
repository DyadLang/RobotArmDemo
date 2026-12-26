# The complete cell: the box is picked up from the table, held only by friction, and put down
@testset "Pick and place with contact" begin
    r = RobotArmDemo.PickAndPlace()
    m = symbolic_container(r)
    at(t, x) = r.sol(t, idxs = x)
    @test SciMLBase.successful_retcode(r.sol)
    lowered, released = 3.6, 4.0          # when the arm has lowered the box, and let go of it
    e = at(lowered + 0.5, m.error)
    # In the air the box hangs in the gripper, away from the table
    @test at(2.4, m.box.frame_a.r_0[3]) ≈ 0.27 atol = 2e-3
    @test abs(at(2.4, m.on_table.F_normal)) < 1e-2
    # How far the box slides through the pads while it is carried
    slide = 1e3 * abs((at(1.8, m.box.frame_a.r_0[3]) - at(1.8, m.gripper.pad_left.r_0[3])) -
                      (at(3.0, m.box.frame_a.r_0[3]) - at(3.0, m.gripper.pad_left.r_0[3])))
    println("  box picked up and put down: ", round(e, digits = 2), " mm off; it slides ",
            round(slide, digits = 3), " mm in the gripper on the way")
    @test slide < 0.1
    @test e <= PLACEMENT_LIMIT
    # At the end the gripper is gone and the box stands on the table
    @test at(5.2, m.robot.frame_tool.r_0[3]) > 0.38
    @test at(5.2, m.on_table.F_normal) ≈ 0.5G rtol = 1e-3
    @test abs(at(5.2, m.grip.left.F_normal)) + abs(at(5.2, m.grip.right.F_normal)) < 1e-2
    @test at(5.2, m.error) <= PLACEMENT_LIMIT

    # Without friction at the pads the box never leaves the table and stays at the pick position
    slippery = RobotArmDemo.PickAndPlaceNoFriction()
    s = symbolic_container(slippery)
    @test SciMLBase.successful_retcode(slippery.sol)
    where_is(t) = slippery.sol(t, idxs = [s.box.frame_a.r_0[i] for i in 1:3])
    @test maximum(where_is(t)[3] for t in 0:0.05:5.2) < 0.125
    @test norm(where_is(5.2) - [0.45, -0.25, 0.12]) < 0.01
end
