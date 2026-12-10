package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;


@Disabled
@TeleOp(name = "TESTE EXPANSION HUB")
public class TestExpansion extends LinearOpMode {

    boolean lastAtc = false, Atc = false;
    TurnOn_TurnOff button = new TurnOn_TurnOff();
    DcMotor motor0, motor1, motor2, motor3;

    public void runOpMode(){


        motor0 = hardwareMap.get(DcMotor.class, "motor0");
        motor1 = hardwareMap.get(DcMotor.class, "motor1");
        motor2 = hardwareMap.get(DcMotor.class, "motor2");
        motor3 = hardwareMap.get(DcMotor.class, "motor3");

        waitForStart();
        while (opModeIsActive()){

            Atc = button.IsActivate(gamepad1.a, lastAtc, Atc);
            lastAtc = gamepad1.a;


            motor0.setPower(Atc ? 1 : 0);
            motor1.setPower(Atc ? 1 : 0);
            motor3.setPower(Atc ? 1 : 0);
            motor2.setPower(Atc ? 1 : 0);

            if (Atc){
                telemetry.addLine("jorge testando o expansion hub");
            }
            else telemetry.addLine("jorge não está testando expansion hub");

            telemetry.update();

        }

    }
}
