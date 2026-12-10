package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.MainMech.LimeLight;
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Servos.GateServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;

/*
 * Levantamento da tabela ValuesToShoot (distancia -> hood + velocidade do shooter).
 * INIT: dpad esq./dir. escolhe o pipeline (0 red up, 1 red down, 2 blue up, 3 blue down)
 * B      -> liga/desliga shooter + midTake + feeder (igual ao FinalTeleOp)
 * RT     -> segura para abrir o gate (so abre com o shooter no alvo)
 * dpad cima/baixo   -> velocidade +20 / -20
 * dpad direita/esq. -> hood +0,01 / -0,01
 */

@Disabled
@TeleOp(name = "ShootingTable", group = "Testes")
public class ShootingTable extends LinearOpMode {

    // Erro maximo de velocidade para liberar o gate (ticks/s)
    private static final double READY_TOL = 40;

    @Override
    public void runOpMode() {
        VoltageSensor vs = hardwareMap.voltageSensor.iterator().next();
        Shooter shooter = new Shooter(vs);
        MidTake midTake = new MidTake();
        Feeder feeder = new Feeder();
        GateServo gate = new GateServo();
        HoodServo hood = new HoodServo();
        LimeLight limelight = new LimeLight();
        TurnOn_TurnOff btn = new TurnOn_TurnOff();

        shooter.init(hardwareMap);
        midTake.init(hardwareMap);
        feeder.init(hardwareMap);
        gate.init(hardwareMap);
        hood.init(hardwareMap);
        limelight.init(hardwareMap);

        int pipeline = 0;
        boolean lastL = false, lastR = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_right && !lastR) pipeline = (pipeline + 1) % 4;
            if (gamepad1.dpad_left && !lastL) pipeline = (pipeline + 3) % 4;
            lastR = gamepad1.dpad_right; lastL = gamepad1.dpad_left;
            telemetry.addData("pipeline", "%d (%s %s)", pipeline,
                    pipeline < 2 ? "RED" : "BLUE", pipeline % 2 == 0 ? "UP" : "DOWN");
            telemetry.addData("hood servo (0..1)", "%.3f", hood.getPosition());
            telemetry.update();
        }
        limelight.TurnON(pipeline < 2, pipeline % 2 == 0);

        double targetVel = 1350, hoodPosition = 0.5;
        boolean on = false, lastB = false, lastUp = false, lastDn = false;
        lastL = false; lastR = false;
        double lastDist = Double.NaN;

        while (opModeIsActive()) {
            on = btn.IsActivate(gamepad1.b, lastB, on);
            if (gamepad1.dpad_up && !lastUp) targetVel += 20;
            if (gamepad1.dpad_down && !lastDn) targetVel = Math.max(0, targetVel - 20);
            if (gamepad1.dpad_right && !lastR) hoodPosition = Math.min(1, hoodPosition + 0.01);
            if (gamepad1.dpad_left && !lastL) hoodPosition = Math.max(0, hoodPosition - 0.01);
            lastB = gamepad1.b; lastUp = gamepad1.dpad_up; lastDn = gamepad1.dpad_down;
            lastR = gamepad1.dpad_right; lastL = gamepad1.dpad_left;

            hood.goToFraction(hoodPosition);

            shooter.Activate(on, targetVel);
            midTake.Activate(on, 30, 16, 0, 0, 1355);
            feeder.activate(false, on);

            double vel = shooter.getVelocity();
            boolean ready = on && Math.abs(targetVel - vel) < READY_TOL;
            gate.ShooterIsWorking(ready && gamepad1.right_trigger > 0.5);

            // So mede com tag valida; senao mantem a ultima distancia boa
            LLResult r = limelight.getResult();
            boolean tag = r != null && r.isValid();
            if (tag) lastDist = limelight.getDistance();

            telemetry.addData("tag vista", tag);
            telemetry.addData("distancia LL (in)", "%.1f", lastDist);
            telemetry.addData("ty", "%.2f", tag ? r.getTy() : Double.NaN);
            telemetry.addData("shooter ligado (B)", on);
            telemetry.addData("vel alvo / real", "%.0f / %.0f", targetVel, vel);
            telemetry.addData("PRONTO p/ atirar", ready);
            telemetry.addData("hood alvo", "%.3f", hoodPosition);
            telemetry.addData("bateria (V)", "%.2f", vs.getVoltage());
            telemetry.addLine();
            telemetry.addLine("Anotar no ValuesToShoot:");
            // a chave agora e a distancia da odometria: anotar a pose do robo no lugar de X, Y, HEADING
            telemetry.addLine(String.format("ponto(X, Y, HEADING, %.3f, %.0f);", hoodPosition, targetVel));
            telemetry.update();
        }

        shooter.Activate(false, 0);
        midTake.spin(false, false);
        feeder.activate(false, false);
        gate.ShooterIsWorking(false);
        hood.stop();
        limelight.TurnOFF();
    }
}
