package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Servos.GateServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;


@Disabled
@TeleOp(name = "ShooterTuning", group = "Testes")
public class ShooterTuning extends LinearOpMode {

    static double P = 62;
    static double F = 16;
    static double D = 5;

    @Override
    public void runOpMode() {


        HoodServo hood = new HoodServo();
        hood.init(hardwareMap);
        GateServo gateServo = new GateServo();
        gateServo.init(hardwareMap);
        Feeder feeder = new Feeder();
        feeder.init(hardwareMap);
        VoltageSensor vs = hardwareMap.voltageSensor.iterator().next();
        Shooter shooter = new Shooter(vs);
        MidTake midTake = new MidTake();
        shooter.init(hardwareMap);
        midTake.init(hardwareMap);
        TurnOn_TurnOff btn = new TurnOn_TurnOff();

        boolean lastB = false, B_ON = false;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        boolean lastA = false, lastY = false;

        boolean lastX = false, X_ON = false;

        boolean lastOpt = false, OptON = true;

        boolean lastRT = false, lastLT = false;

        boolean lastUp2 = false, lastDown2 = false;

        int rpm = 1400;

        double potence = 0f;

        double targetHood = 0;


        waitForStart();

        while (opModeIsActive()) {
            // B do gamepad1 liga/desliga os dois juntos



           if (gamepad2.dpad_up && !lastUp2) targetHood += 20;
           if (gamepad2.dpad_down && !lastDown2) targetHood -= 20;

           lastUp2 = gamepad2.dpad_up; lastDown2 = gamepad2.dpad_down;

           hood.goToFraction(0.5);
           B_ON = btn.IsActivate(gamepad1.b, lastB, B_ON);
           lastB = gamepad1.b;

           OptON = btn.IsActivate(gamepad1.options, lastOpt, OptON);
           lastOpt = gamepad1.options;

           X_ON = btn.IsActivate(gamepad1.x, lastX, X_ON);
           lastX = gamepad1.x;


           if (gamepad1.dpad_up && !lastUp) P += 0.5;
           if (gamepad1.dpad_down && !lastDown) P -= 0.5;
           if (gamepad1.dpad_left && !lastLeft) F += 0.5;
           if (gamepad1.dpad_right && !lastRight) F -= 0.5;
           if (gamepad1.right_trigger > 0.5 && !lastRT) D += 0.5;
           if (gamepad1.left_trigger > 0.5 && !lastLT) D -= 0.5;

           if (gamepad1.back){ P = 0; D = 0; F = 0;}


           lastLT = gamepad1.left_trigger > 0.5; lastRT = gamepad1.right_trigger > 0.5;
           lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
           lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;

           if (gamepad1.a && !lastA) {rpm += 15; potence += 0.05f;}
           if (gamepad1.y && !lastY) {rpm -= 15; potence -= 0.05f;}

           lastY = gamepad1.y;
           lastA = gamepad1.a;

           shooter.DualTune(P,0,0, F, B_ON ? rpm : 0, potence, OptON, OptON);
           midTake.DualTune(P, 0, 0, F, B_ON ? rpm : 0, potence, OptON,OptON);



            gateServo.ShooterIsWorking(X_ON);
           feeder.activate(false, B_ON);

           telemetry.addData("P", P);
           telemetry.addData("F", F);
           telemetry.addData("D", D);
           telemetry.addData("Target", rpm);
           telemetry.addData("rpm shooter", shooter.getVelocity());
           telemetry.addData("potencia auxiliar Midtake", midTake.getAssistPower());
           telemetry.addLine("====================================");
           telemetry.addData("Mode Tune", OptON ?"PF + rpm" : "Potência");
           telemetry.addData("target tuning", targetHood);
           telemetry.update();



        }
        shooter.Tune(P, 0, 0, F, 0);
        midTake.Tune(P, 0, 0, F, 0);
    }
}
