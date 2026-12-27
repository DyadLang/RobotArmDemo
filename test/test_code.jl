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
    continuous = RobotArmDemo.Place5kgCorrected()
    @test 1000norm(box - PLACE) ≈ continuous.sol(T_MEASURE, idxs = symbolic_container(continuous).error) atol = 0.01

    # The tuned gains work at 1 kHz too. They follow the plan more closely than the starting ones.
    tuned = RobotArmDemo.SampledPlace5kgTuned()
    n = symbolic_container(tuned)
    @test SciMLBase.successful_retcode(tuned.sol)
    times = 0.3:0.02:3.2
    distances(sol, model) = [1000norm(sol(t, idxs = [model.box.frame_a.r_0[i] for i in 1:3]) - planned(t)) for t in times]
    path = r.sol[[m.reference.q_ref[i] for i in 1:6]]
    planned(t) = (tool_pose(REF, path[round(Int, 1000t) + 1]) * [0, 0, 0.12, 1])[1:3]
    rms(x) = sqrt(sum(abs2, x) / length(x))
    before, after = rms(distances(r.sol, m)), rms(distances(tuned.sol, n))
    at_rest = 1000norm(tuned.sol(T_MEASURE, idxs = [n.box.frame_a.r_0[i] for i in 1:3]) - PLACE)
    println("  tracking error at 1 kHz: ", round(before, digits = 2), " mm RMS with the starting gains, ", round(after, digits = 2),
            " mm with the tuned ones, which place the box within ", round(at_rest, digits = 2), " mm")
    @test after < 0.75before
    @test at_rest <= PLACEMENT_LIMIT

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
        @test all(isfile, joinpath.(code.folder, ("top.c", "top.h", "parameters.h")))
        # `parameters.h` is valid C and fits the generated struct
        @test success(`$(RobotArmDemo.SynchJulia.cc()) -fsyntax-only -Werror=missing-braces -x c $(joinpath(code.folder, "parameters.h"))`)
    end
    # Values set in an analysis reach the C code and the header
    wrist = RobotArmDemo.WristControllerCode()
    @test (wrist.parameters.Kp, wrist.parameters.Kd, wrist.parameters.stiffness) == (1.0e3, 20.0, 6.0e3)
    @test occursin("6000.0, /* stiffness */", read(joinpath(wrist.folder, "parameters.h"), String))
    load = r.sol[m.controller.statics.tau[4]]
    difference = maximum(eachindex(torque)) do k
        c = only(run_controller(wrist, q_ref[k][4], qd_ref[k][4], load[k], q_motor[k][4], qd_motor[k][4]))
        abs(c - torque[k][4]) / abs(torque[k][4])
    end
    @test difference <= CODE_LIMIT
    # A wrong gain would be noticed
    joint.parameters.Kp *= 1.001
    @test joint_difference() > CODE_LIMIT
end
