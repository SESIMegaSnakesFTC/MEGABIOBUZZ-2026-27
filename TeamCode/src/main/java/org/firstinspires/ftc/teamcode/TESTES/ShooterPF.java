package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Servos.GateServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;

import java.util.Locale;

/*
 * TUNER P e F do shooter (mesmo controle do Tele). So gamepad1.
 *
 *   A ......... liga / desliga shooter + midTake
 *   ^ v ....... P +-1          < > ....... F +-1
 *   LB / RB ... alvo -100 / +100 rpm
 *   RT ........ feeder (so empurra com o shooter ESTAVEL)    Y ... volta bola
 *
 * Roteiro:
 *   1. P = 0. Sobe F ate a "Vel" parar perto do alvo (erro pequeno, sem bola).
 *   2. Sobe P ate a "Queda" do tiro ficar pequena e voltar rapido, sem oscilar.
 *      Se a Vel fica tremendo parada, P alto demais: desce 1.
 *   3. Copia a linha do final para o Shooter.java.
 */
@TeleOp(name = "Shooter P F", group = "Testes")
public class ShooterPF extends LinearOpMode {

    @Override
    public void runOpMode() {
        Shooter shooter = new Shooter();
        MidTake midTake = new MidTake();
        Feeder feeder = new Feeder();
        GateServo gate = new GateServo();
        HoodServo hood = new HoodServo();
        shooter.init(hardwareMap);
        midTake.init(hardwareMap);
        feeder.init(hardwareMap);
        gate.init(hardwareMap);
        hood.init(hardwareMap);

        double p = Shooter.kP, f = Shooter.kF;
        double alvoRpm = 2346;   // tuning 12/12 (1095 ticks/s)
        boolean ligado = false;
        boolean lA = false, lUp = false, lDown = false, lL = false, lR = false, lLB = false, lRB = false;

        // pior queda abaixo do alvo na ultima janela de 1 s (tiro)
        ElapsedTime janela = new ElapsedTime();
        double minVel = Double.MAX_VALUE, queda = 0;

        gate.ShooterIsWorking(false);
        telemetry.addLine("Pronto. A liga o shooter.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a && !lA) ligado = !ligado;
            if (gamepad1.dpad_up && !lUp) p += 1;
            if (gamepad1.dpad_down && !lDown) p = Math.max(0, p - 1);
            if (gamepad1.dpad_right && !lR) f += 1;
            if (gamepad1.dpad_left && !lL) f = Math.max(0, f - 1);
            if (gamepad1.right_bumper && !lRB) alvoRpm = Math.min(6000, alvoRpm + 100);
            if (gamepad1.left_bumper && !lLB) alvoRpm = Math.max(0, alvoRpm - 100);
            lA = gamepad1.a; lUp = gamepad1.dpad_up; lDown = gamepad1.dpad_down;
            lL = gamepad1.dpad_left; lR = gamepad1.dpad_right;
            lLB = gamepad1.left_bumper; lRB = gamepad1.right_bumper;

            double alvo = Shooter.rpmToTicks(alvoRpm);   // hub trabalha em ticks/s

            // setPIDF so guarda; o Activate reenvia ao hub com o fator de bateria
            shooter.setPIDF(p, Shooter.kI, Shooter.kD, f);
            shooter.Activate(ligado, alvo);
            midTake.run(ligado);
            Shooter.FeedState estado = shooter.updateFeedState(ligado, alvo);
            gate.ShooterIsWorking(ligado);
            if (ligado) hood.forceDown();
            feeder.activate(gamepad1.y,
                    gamepad1.right_bumper);

            double vel = Math.abs(shooter.getVelocityRpm());   // rpm; encoder le negativo
            if (ligado) minVel = Math.min(minVel, vel);
            if (janela.seconds() >= 1.0) {
                queda = minVel == Double.MAX_VALUE ? 0 : Math.max(0, alvoRpm - minVel);
                minVel = Double.MAX_VALUE;
                janela.reset();
            }

            telemetry.addData("Shooter", ligado ? "LIGADO" : "desligado");
            telemetry.addData("Estado", estado);
            telemetry.addData("Alvo", "%.0f rpm", alvoRpm);
            telemetry.addData("Vel", "%.0f rpm", vel);
            telemetry.addData("Erro", "%.0f rpm", alvoRpm - vel);
            telemetry.addData("Queda (1 s)", "%.0f rpm", queda);
            telemetry.addLine();
            telemetry.addData("P", "%.1f", p);
            telemetry.addData("F", "%.1f", f);
            telemetry.addData("Bateria", "%.2f V", shooter.getBatteryVolts());
            telemetry.addLine();
            telemetry.addLine(String.format(Locale.US, "kP = %.1f, kF = %.1f;", p, f));
            telemetry.update();
        }

        shooter.Activate(false, 0);
        midTake.run(false);
        feeder.activate(false, false);
        gate.ShooterIsWorking(false);
    }
}
