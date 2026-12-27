# Placement accuracy with a payload fixed to the tool. The limits are from
# https://github.com/DyadLang/DyadDemos/issues/62 and were set before the first run.
@testset "The named pose is within 600 mm" begin
    @test norm(PLACE) <= 0.6
end

@testset "Placement error" begin
    function miss(analysis)
        r = analysis()
        @test SciMLBase.successful_retcode(r.sol)
        return r.sol(T_MEASURE, idxs = symbolic_container(r).error)
    end
    light, light_corrected = miss(RobotArmDemo.Place500g), miss(RobotArmDemo.Place500gCorrected)
    heavy, corrected = miss(RobotArmDemo.Place5kg), miss(RobotArmDemo.Place5kgCorrected)
    payload_only, wrong = miss(RobotArmDemo.Place5kgPayloadOnly), miss(RobotArmDemo.Place5kgWrongPayload)
    for (name, e) in ("0.5 kg, no correction" => light, "0.5 kg, corrected" => light_corrected,
                      "5 kg, no correction" => heavy, "5 kg, corrected" => corrected,
                      "5 kg, payload known but gear twist ignored" => payload_only,
                      "5 kg, corrected but told 0.5 kg" => wrong)
        println("  ", rpad(name, 44), round(e, digits = 2), " mm")
    end
    @test light <= PLACEMENT_LIMIT
    @test light_corrected <= PLACEMENT_LIMIT
    # The heavier payload is what makes the error grow
    @test heavy > light
    # The correction removes at least half of the 5 kg error
    @test corrected <= heavy / 2
    # Knowing the payload is not enough: the gears' twist needs its own correction
    @test corrected < payload_only < heavy
    # Told the wrong payload, it does worse than when told the right one
    @test corrected < wrong
end

# Where the box ends up without friction, worked out by hand from the URDF. The motor stops where
# the position gain balances the weight the controller doesn't know about, and the joint is behind
# it by the gear's twist.
function resting_place(q_ref; payload, told)
    known = gravity_torque(with_payload(REF, told), q_ref, G)
    Kp = [1.0e4, 1.0e4, 1.0e4, 1.0e3, 1.0e3, 1.0e3]
    q = q_ref
    for _ in 1:20
        weight = gravity_torque(with_payload(REF, payload), q, G)
        q = q_ref + known ./ STIFFNESS - (weight - known) ./ Kp - weight ./ STIFFNESS
    end
    return (tool_pose(REF, q) * [0, 0, 0.12, 1])[1:3]
end

@testset "Placement without friction matches a hand calculation" begin
    r = TransientAnalysis(; name = :no_friction, stop = 9.0, abstol = 1e-9, reltol = 1e-9,
        model = RigidPickPlace(; name = :model, payload = 5.0, payload_told = 0.5, correction = 1.0, friction_scale = zeros(6)))
    m = symbolic_container(r)
    expected = 1000norm(resting_place(r.sol(9.0, idxs = [m.controller.q_ref[i] for i in 1:6]); payload = 5.0, told = 0.5) - PLACE)
    println("  5 kg, corrected but told 0.5 kg, no friction: ", round(r.sol(9.0, idxs = m.error), digits = 4), " mm, by hand ", round(expected, digits = 4), " mm")
    @test r.sol(9.0, idxs = m.error) ≈ expected atol = 1e-3
end
