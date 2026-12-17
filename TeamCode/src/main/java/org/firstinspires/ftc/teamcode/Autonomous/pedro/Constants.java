package org.firstinspires.ftc.teamcode.Autonomous.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);   // freia os motores ao soltar os analógicos
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.6528146698718933);
        c.yPodOffset.set(-6.019615714005599);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    // TeleOp e Tuning: sem limite de velocidade
    public static ForesightConfig foresightConfig = new ForesightConfig(Constants::ganhos);

    // Autonomos: mesmos ganhos + limite de velocidade
    public static ForesightConfig foresightConfigAuto = new ForesightConfig(c -> {
        ganhos(c);
        // TODO: ajustar a velocidade dos autonomos (fracao 0-1 da velocidade maxima; 0.6 ~ 47 in/s a frente)
        c.maxPathSpeed.set(0.8);
    });

    // Ganhos tunados (ForesightTuner): manter os dois configs em sincronia aqui
    private static void ganhos(ForesightConfig c) {
                Controller primaryTranslationalForward = Controller.proportional(0.42228953786092627);
                Controller secondaryTranslationalForward = Controller.proportional(0.1560247004553442);
                Controller primaryTranslationalLateral = Controller.proportional(0.6515488144872029);
                Controller secondaryTranslationalLateral = Controller.proportional(0.24072987724805925);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01225285536436348));
                c.brake.set(Controller.proportionalFeedforward(0.010414927059708957));

                c.headingFeedback.set(Controller.proportional(6.876448284176377));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06553841549486823, 0.005390371121135613));

                c.linearBrakeCoefficients.set(Matrix.diag(0.13802325545398056, 0.094566431397842));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002009381342080746, 0.0018590605729579986));

                c.maxAchievableForwardVelocity.set(78.83233500192281);
                c.maxAchievableStrafeVelocity.set(61.502609237469244);
                c.naturalForwardDeceleration.set(34.17722709369183);
                c.naturalStrafeDeceleration.set(79.92526504349405);
    }

    public static Follower create(HardwareMap h) {
        return create(h, foresightConfig);
    }

    /** Follower dos autonomos (com limite de velocidade). */
    public static Follower createAuto(HardwareMap h) {
        return create(h, foresightConfigAuto);
    }

    private static Follower create(HardwareMap h, ForesightConfig fc) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(fc)
        );
    }

}