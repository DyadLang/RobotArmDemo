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
