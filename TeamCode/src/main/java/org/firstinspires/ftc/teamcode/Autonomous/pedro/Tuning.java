package org.firstinspires.ftc.teamcode.Autonomous.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.pedropathing.algorithm.Foresight;
import org.firstinspires.ftc.teamcode.Mech.SecondaryMech.PinpointConf;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.procedures.Tests;

public class Tuning {

    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> PinpointConf.create(hardwareMap),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig)
        );
    }
    @Tuner
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig),
                hardwareMap -> PinpointConf.create(hardwareMap),
                () -> new Foresight(Constants.foresightConfig)
        );
    }


}