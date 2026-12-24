@testset "Contact carries the ball's weight" begin
    r = RobotArmDemo.TestContactDropTransient()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    @test r.sol(1.0, idxs = m.contact.Fn) ≈ 0.1 * G rtol = 1e-3
    @test r.sol(1.0, idxs = m.contact.pen) ≈ 0.1 * G / 1e4 rtol = 1e-3
    @test minimum(r.sol[m.contact.Fn]) > -1e-6
end
