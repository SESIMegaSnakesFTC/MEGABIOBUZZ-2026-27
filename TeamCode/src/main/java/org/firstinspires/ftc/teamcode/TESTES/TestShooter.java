package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;

@TeleOp(name = "TestShooter")
public class TestShooter extends LinearOpMode {

    public void runOpMode(){

        DcMotor shooter;

        DcMotor midTake;

        TurnOn_TurnOff button = new TurnOn_TurnOff();

        shooter = hardwareMap.get(DcMotor.class, "shooter");
        midTake = hardwareMap.get(DcMotor.class, "midTake");

        boolean RT_ON = false, lastRT = false;
        boolean LT_ON = false, lastLT = false;

        waitForStart();
        while (opModeIsActive()){

            RT_ON = button.IsActivate(gamepad1.right_trigger > 0.5, lastRT, RT_ON);
            lastRT = gamepad1.right_trigger > 0.5;

            shooter.setPower(RT_ON ? 1 : 0);

            LT_ON = button.IsActivate(gamepad1.left_trigger > 0.5, lastLT, LT_ON);
            lastLT = gamepad1.left_trigger > 0.5;

            midTake.setPower(LT_ON ? 1 : 0);


            telemetry.addData("RT", RT_ON);
            telemetry.addData("RT pressed", gamepad1.right_trigger);
            telemetry.addData("LT", LT_ON);
            telemetry.addData("LT pressed", gamepad1.left_trigger);

            telemetry.update();
        }
    }
}
