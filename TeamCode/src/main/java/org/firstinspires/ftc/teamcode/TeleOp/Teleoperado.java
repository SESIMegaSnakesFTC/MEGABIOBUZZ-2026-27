package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mech.Chassi;
import org.firstinspires.ftc.teamcode.Mech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.Gate;
import org.firstinspires.ftc.teamcode.Mech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.RampaFlower;
import org.firstinspires.ftc.teamcode.Mech.Shooter;

@TeleOp(name = "Teleop", group = "TeleOp")
public class Teleoperado extends LinearOpMode {

    @Override
    public void runOpMode() {
        Chassi chassi = new Chassi(hardwareMap);
        RampaFlower rampa = new RampaFlower(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        MidTake midTake = new MidTake(hardwareMap);
        Gate gate = new Gate(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            chassi.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, gamepad1.back);
            rampa.toggle(gamepad1.left_bumper);
            feeder.run(gamepad1.right_bumper, gamepad1.y);
            shooter.update(gamepad1.right_trigger > 0.5, gamepad1.dpad_up, gamepad1.dpad_down);
            midTake.follow(shooter);
            gate.update(shooter.isOn(), shooter.atSpeed());

            telemetry.addData("Hold (Back)", chassi.isHolding() ? "LIGADO" : "desligado");
            telemetry.addData("Posicao", "x=%.1f y=%.1f", chassi.getPose().x(), chassi.getPose().y());
            telemetry.addData("Rampa aberta", rampa.isOpen());
            telemetry.addData("Shooter", shooter.isOn() ? "LIGADO" : "desligado");
            telemetry.addData("Shooter alvo / medido", "%.0f / %.0f", shooter.getTarget(), shooter.getVelocity());
            telemetry.addData("RPM shooter / midtake", "%.0f / %.0f", shooter.getVelocity() * 60 / 28, midTake.getRpm());
            telemetry.addData("Gate", gate.isOpen() ? "ABERTA" : "fechada");
            telemetry.update();
        }
    }
}
