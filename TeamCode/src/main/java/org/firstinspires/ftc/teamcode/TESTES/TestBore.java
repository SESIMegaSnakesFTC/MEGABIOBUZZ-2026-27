package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;

@Disabled
@TeleOp(name = "TestPoseShooter")
public class TestBore extends LinearOpMode {

    Shooter shooter = new Shooter();


    public void runOpMode(){

        shooter.init(hardwareMap);

        waitForStart();
        while(opModeIsActive()){


            double posShooter = shooter.getVelocityRpm();


            telemetry.addData("Shooter", posShooter);
            telemetry.update();
        }
    }
}
