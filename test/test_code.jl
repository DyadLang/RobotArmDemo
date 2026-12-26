# The generated C code against the Dyad controller, on the signals recorded while the controller
# moves the 5 kg payload at 1 kHz. The limit is from DyadDemos#62.
const CODE_LIMIT = 1e-6

@testset "The controller runs at 1 kHz and as C code" begin
    r = RobotArmDemo.SampledPlace5kg()
    m = symbolic_container(r)
    @test SciMLBase.successful_retcode(r.sol)
    # Sampling at 1 kHz doesn't cost accuracy
    box = r.sol(T_MEASURE, idxs = [m.box.frame_a.r_0[i] for i in 1:3])
    println("  5 kg, corrected, controller at 1 kHz: ", round(1000norm(box - PLACE), digits = 2), " mm")
    @test 1000norm(box - PLACE) <= PLACEMENT_LIMIT

    # What went into and came out of the Dyad controller at every sample
    recorded(name) = r.sol[[getproperty(m.controller, name)[i] for i in 1:6]]
    payload = r.sol[m.controller.payload]
    q_ref, qd_ref, q_motor, qd_motor, torque = recorded.((:q_ref, :qd_ref, :q_motor, :qd_motor, :tau_cmd))
    @test length(torque) >= 3500
    @test maximum(maximum(q) - minimum(q) for q in eachrow(reduce(hcat, q_motor))) > 0.5   # it moves

    arm = RobotArmDemo.ArmControllerCode()
    difference = maximum(eachindex(torque)) do k
        c = only(run_controller(arm, payload[k], q_ref[k], qd_ref[k], q_motor[k], qd_motor[k]))
        norm(c - torque[k]) / norm(torque[k])
    end
    println("  C code of the arm controller: largest relative difference ", difference, " over ", length(torque), " samples")
    @test difference <= CODE_LIMIT

    # One joint, with the shoulder's gains and the torque that the arm model asks for
    joint = RobotArmDemo.JointControllerCode()
    load = r.sol[m.controller.statics.tau[2]]
    joint_difference() = maximum(eachindex(torque)) do k
        c = only(run_controller(joint, q_ref[k][2], qd_ref[k][2], load[k], q_motor[k][2], qd_motor[k][2]))
        abs(c - torque[k][2]) / abs(torque[k][2])
    end
    difference = joint_difference()
    println("  C code of one joint controller: largest relative difference ", difference)
    @test difference <= CODE_LIMIT

    # The C files are there to take away
    for code in (joint, arm)
        @test all(isfile, joinpath.(code.folder, ("top.c", "top.h")))
    end
    # A wrong gain would be noticed
    joint.parameters.Kp *= 1.001
    @test joint_difference() > CODE_LIMIT
end
