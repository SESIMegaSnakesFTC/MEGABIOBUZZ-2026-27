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
 * TUNING DO SHOOTER + MIDTAKE, tudo pelas setinhas (mesma logica do Tele/autos).
 *
 *   gamepad1 ^ v ... P        gamepad1 < > ... F
 *   gamepad2 ^ v ... D        gamepad2 < > ... ALVO (ticks/s)
 *   P e D: so no shooter. F: shooter e midTake (midTake usa P baixo + alvo +50, ver MidTake).
 *   A .............. liga / desliga os dois
 *   X .............. abre / fecha o gate     RT (segurar) ... feeder
 *   B .............. liga / desliga o midTake (testar o shooter sozinho)
 *
 * Roteiro: F ate a velocidade parada ficar no alvo, P ate recuperar rapido do tiro
 * sem oscilar, D para cortar o tranco. Menor "Queda" e "Oscil." = melhor.
 * Os ganhos sao static: valem para o  if (!openLoop){
            midtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            openLoop = true;
        }TeleOp ate reiniciar o app do robo.
 */

@TeleOp(name = "Tuning Shooter ", group = "Testes")
public class TuningShooterMidTake extends LinearOpMode {

    // passo zero = a setinha nao faz nada
    private static final double PASSO_P = 1, PASSO_D = 0.5, PASSO_F = 0.5, PASSO_ALVO = 100;

    /** Estatistica de um motor em janelas de 1 s. */
    private static class Medida {
        double soma, soma2, min = Double.MAX_VALUE;
        int n;
        double oscilacao = Double.NaN, queda = Double.NaN;

        void add(double vel) {
            vel = Math.abs(vel);   // encoder le negativo; sem abs a "Queda" saia 3400
            soma += vel;
            soma2 += vel * vel;
            min = Math.min(min, vel);
            n++;
        }

        void fecha(double alvo) {
            if (n > 2) {
                double media = soma / n;
                oscilacao = Math.sqrt(Math.max(0, soma2 / n - media * media));
                queda = Math.max(0, alvo - min);   // pior queda abaixo do alvo (tiro)
            } else {
                oscilacao = queda = Double.NaN;
            }
            soma = soma2 = 0;
            min = Double.MAX_VALUE;
            n = 0;
        }
    }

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

        double p = Shooter.kP, d = Shooter.kD, f = Shooter.kF;
        double alvo = 1095;   // tuning 12/12 (2346 rpm)
        boolean ligado = false, gateAberto = false, comMidTake = true;

        boolean lA = false, lX = false, lB = false;
        boolean l1U = false, l1D = false, l1L = false, l1R = false;
        boolean l2U = false, l2D = false, l2L = false, l2R = false;

        ElapsedTime janela = new ElapsedTime();
        Medida mSh = new Medida(), mMt = new Medida();

        gate.ShooterIsWorking(false);
        telemetry.addLine("Pronto. A liga.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---- botoes (borda de subida) ----
            if (gamepad1.a && !lA) ligado = !ligado;
            if (gamepad1.x && !lX) gateAberto = !gateAberto;
            if (gamepad1.b && !lB) comMidTake = !comMidTake;

            if (gamepad1.dpad_up && !l1U) p += PASSO_P;
            if (gamepad1.dpad_down && !l1D) p -= PASSO_P;
            if (gamepad1.dpad_right && !l1R) f += PASSO_F;
            if (gamepad1.dpad_left && !l1L) f -= PASSO_F;
            if (gamepad2.dpad_up && !l2U) d += PASSO_D;
            if (gamepad2.dpad_down && !l2D) d -= PASSO_D;
            if (gamepad2.dpad_right && !l2R) alvo += PASSO_ALVO;
            if (gamepad2.dpad_left && !l2L) alvo -= PASSO_ALVO;

            p = Math.max(0, p);
            d = Math.max(0, d);
            f = Math.max(0, Math.round(f * 1000) / 1000.0);
            alvo = Math.max(0, Math.min(Shooter.MAX_TICKS_PER_SEC, alvo));

            lA = gamepad1.a; lX = gamepad1.x; lB = gamepad1.b;
            l1U = gamepad1.dpad_up; l1D = gamepad1.dpad_down; l1L = gamepad1.dpad_left; l1R = gamepad1.dpad_right;
            l2U = gamepad2.dpad_up; l2D = gamepad2.dpad_down; l2L = gamepad2.dpad_left; l2R = gamepad2.dpad_right;

            // ---- mecanismos (Activate so reenvia PIDF quando muda) ----
            shooter.setPIDF(p, Shooter.kI, d, f);
            shooter.Activate(ligado, alvo);
            midTake.run(ligado && comMidTake);
            gate.ShooterIsWorking(gateAberto);
            feeder.activate(false, gamepad1.right_bumper);
            if (ligado) hood.forceDown();

            // ---- medicao ----
            double velSh = shooter.getVelocity();
            double velMt = midTake.getVelocity();
            if (ligado) {
                mSh.add(velSh);
                mMt.add(velMt);
            }
            if (janela.seconds() >= 1.0) {
                mSh.fecha(alvo);
                mMt.fecha(alvo);
                janela.reset();
            }

            // ---- telemetria ----
            telemetry.addData("Ligado (A) / MidTake (B)", "%s / %s", ligado ? "SIM" : "nao", comMidTake ? "junto" : "DESLIGADO");
            telemetry.addData("ALVO", "%.0f ticks/s (%.0f RPM)", alvo, Shooter.ticksToRpm(alvo));
            telemetry.addData("P / D / F (shooter)", "%.2f / %.2f | %.3f", p, d, f);
            telemetry.addLine(String.format(Locale.US, "         %8s %8s", "SHOOTER", "MIDTAKE"));
            telemetry.addLine(String.format(Locale.US, "Vel      %8.0f %8.0f", velSh, velMt));
            telemetry.addLine(String.format(Locale.US, "RPM      %8.0f %8.0f", Shooter.ticksToRpm(velSh), Shooter.ticksToRpm(velMt)));
            telemetry.addLine(String.format(Locale.US, "Potencia %8.2f %8.2f", shooter.getControlPower(), midTake.getAssistPower()));
            telemetry.addLine(String.format(Locale.US, "Corrente %8.2f %8.2f A", shooter.getCurrentAmps(), midTake.getCurrentAmps()));
            telemetry.addLine(String.format(Locale.US, "Oscil.   %8.1f %8.1f", mSh.oscilacao, mMt.oscilacao));
            telemetry.addLine(String.format(Locale.US, "Queda    %8.1f %8.1f", mSh.queda, mMt.queda));
            telemetry.addData("Bateria", "%.2f V (fator %.3f)", shooter.getBatteryVolts(), shooter.getBatteryFactor());
            telemetry.addData("Gate (X) / Feeder (RT)", "%s / %s",
                    gateAberto ? "ABERTO" : "fechado", gamepad1.right_trigger > 0.5 ? "ATIRANDO" : "parado");
            telemetry.addLine("------------- COPIAR -------------");
            telemetry.addLine(String.format(Locale.US, "kP = %.2f, kD = %.2f, kF = %.3f;", p, d, f));
            telemetry.update();
        }

        shooter.Activate(false, 0);
        midTake.run(false);
        feeder.activate(false, false);
        gate.ShooterIsWorking(false);
        hood.stop();
    }
}
