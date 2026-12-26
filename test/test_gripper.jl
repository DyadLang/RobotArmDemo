# The gripper and its contact, checked against hand calculations: 0.5 kg boxes, friction 0.6
@testset "Friction holds a box on a table" begin
    r = RobotArmDemo.TestBoxOnTableTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    at(x) = r.sol(1.0, idxs = x)
    @test at(m.under_stays.F_normal) ≈ 0.5G rtol = 1e-4
    # 2 N is less than friction can hold: the box only creeps
    @test abs(at(m.stays.r_0[1])) < 0.2e-3
    # 4 N is more: the rest speeds the box up
    @test at(m.slides.v_0[1]) ≈ (4 - 0.6 * 0.5G) / 0.5 rtol = 1e-3
    # Pushed through its centre of mass, the box doesn't tip or turn
    @test abs(at(m.slides.r_0[2])) < 1e-6
    @test at(m.slides.r_0[3]) ≈ 0.03 atol = 1e-4
end

@testset "The gripper holds a box by friction" begin
    height(r, t) = r.sol(t, idxs = symbolic_container(r).box.r_0[3])
    r = RobotArmDemo.TestGripTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    # The motor's 60 N are shared by the two pads
    @test r.sol(1.5, idxs = m.grip.left.F_normal) ≈ 30 rtol = 1e-3
    @test r.sol(1.5, idxs = m.grip.right.F_normal) ≈ 30 rtol = 1e-3
    # The box pulls the pads down with its whole weight, and the table carries nothing
    @test r.sol(1.5, idxs = m.grip.left.F_total[3] + m.grip.right.F_total[3]) ≈ -0.5G rtol = 1e-3
    @test abs(r.sol(1.5, idxs = m.under_box.F_normal)) < 1e-2
    @test height(r, 1.5) - height(r, 0.5) ≈ 0.05 atol = 0.1e-3
    # The two bodies push on each other with opposite forces and moments, taken about the world's origin
    for contact in (m.grip.left, m.grip.right, m.under_box), t in (0.15, 0.25, 0.75, 1.5)
        in_world(frame) = begin
            R = reshape(r.sol(t, idxs = [frame.R[i, j] for j in 1:3 for i in 1:3]), 3, 3)
            position, f, tau = (r.sol(t, idxs = [x[i] for i in 1:3]) for x in (frame.r_0, frame.f, frame.tau))
            [R' * f; R' * tau + cross(position, R' * f)]
        end
        @test in_world(contact.frame_a) ≈ -in_world(contact.frame_b) atol = 1e-9
    end
    # Nothing pulls: every contact force is zero or more
    @test minimum(minimum, r.sol[[m.grip.left.Fn[i] for i in 1:4]]) >= 0
    # Without friction the pads slip off and the box stays on the table
    slippery = RobotArmDemo.TestGripNoFrictionTransient()
    @test SciMLBase.successful_retcode(slippery.sol)
    @test abs(height(slippery, 1.5) - height(slippery, 0.5)) < 0.1e-3
end
