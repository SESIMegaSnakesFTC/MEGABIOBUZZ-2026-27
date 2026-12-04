package org.firstinspires.ftc.teamcode.Testes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "TestPotence", group = "TeleOp")
public class TestPotence extends LinearOpMode {



    public void runOpMode() {

        DcMotor feeder;
        feeder = hardwareMap.get(DcMotor.class, "feeder");

        waitForStart();
        while (opModeIsActive()){


            feeder.setPower(gamepad1.right_trigger > 0.5 ? 0.5 : (gamepad1.y ? -0.5 : 0));
        }
    }
}
