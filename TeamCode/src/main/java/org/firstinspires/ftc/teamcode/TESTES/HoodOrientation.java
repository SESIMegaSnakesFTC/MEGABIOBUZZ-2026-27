package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;

@Disabled
@TeleOp(name = "Hood")
public class HoodOrientation extends LinearOpMode {

    public void runOpMode(){

        Feeder feeder = new Feeder();

        feeder.init(hardwareMap);

        waitForStart();
        while (opModeIsActive()){

            double ladoHood = feeder.getHoodPos();


            telemetry.addData("Posição", ladoHood);
        }
    }
}
