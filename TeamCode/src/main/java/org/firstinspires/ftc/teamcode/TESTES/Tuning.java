package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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
 * TUNING MANUAL DO PIDF DO SHOOTER (gamepad1)
 *
 *   A ............ liga / desliga shooter + midTake
 *   dpad < > ..... escolhe o valor (ALVO, P, I, D, F)
 *   dpad ^ v ..... aumenta / diminui o valor escolhido
 *   LB / RB ...... passo menor (/10) / maior (x10)
 *   X ............ abre / fecha o gate
 *   RT (segurar) . feeder (atira)
 *   B ............ volta tudo para o valor do Shooter.java
 *
 * ROTEIRO:
 *   1) P = I = D = 0. Liga (A). Ajuste o F ate a velocidade ficar perto do alvo.
 *   2) Suba o P ate recuperar rapido depois do tiro, sem oscilar.
 *   3) Se ficar sempre um pouco abaixo do alvo, um pouco de I. D normalmente 0.
 *   4) Copie a linha "COPIAR" para o Shooter.java (kP, kI, kD, kF).
 *
 * Os ganhos sao static: valem para o TeleOp ate reiniciar o app do robo.
 */
@Disabled
@TeleOp(name = "Tuning Shooter PIDF", group = "Testes")
public class Tuning extends LinearOpMode {

    private static final String[] NOMES = {"ALVO", "P", "I", "D", "F"};
    private static final double[] PASSO_BASE = {20, 1, 0.5, 0.5, 0.1};
    private static final double TOL_PRONTO = 40;   // ticks/s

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

        final double[] padrao = {1295, Shooter.kP, Shooter.kI, Shooter.kD, Shooter.kF};
        double[] v = padrao.clone();   // ALVO, P, I, D, F
        int sel = 0;
        double mult = 1;
        boolean ligado = false, gateAberto = false;

        boolean lastA = false, lastB = false, lastX = false, lastLB = false, lastRB = false;
        boolean lastUp = false, lastDn = false, lastL = false, lastR = false;

        // estatistica em janelas de 1 s
        ElapsedTime janela = new ElapsedTime();
        double somaErro = 0, soma = 0, soma2 = 0;
        int n = 0;
        double erroMedio = Double.NaN, oscilacao = Double.NaN;

        gate.ShooterIsWorking(false);
        telemetry.addLine("Tuning Shooter PIDF pronto. A liga o shooter.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---- botoes (borda de subida) ----
            if (gamepad1.a && !lastA) ligado = !ligado;
            if (gamepad1.x && !lastX) gateAberto = !gateAberto;
            if (gamepad1.b && !lastB) v = padrao.clone();
            if (gamepad1.dpad_right && !lastR) sel = (sel + 1) % NOMES.length;
            if (gamepad1.dpad_left && !lastL) sel = (sel + NOMES.length - 1) % NOMES.length;
            if (gamepad1.left_bumper && !lastLB) mult = Math.max(0.1, mult / 10);
            if (gamepad1.right_bumper && !lastRB) mult = Math.min(10, mult * 10);

            double passo = PASSO_BASE[sel] * mult;
            if (gamepad1.dpad_up && !lastUp) v[sel] += passo;
            if (gamepad1.dpad_down && !lastDn) v[sel] -= passo;
            v[sel] = Math.max(0, Math.round(v[sel] * 1000) / 1000.0);
            v[0] = Math.min(Shooter.MAX_TICKS_PER_SEC, v[0]);

            lastA = gamepad1.a; lastB = gamepad1.b; lastX = gamepad1.x;
            lastLB = gamepad1.left_bumper; lastRB = gamepad1.right_bumper;
            lastUp = gamepad1.dpad_up; lastDn = gamepad1.dpad_down;
            lastL = gamepad1.dpad_left; lastR = gamepad1.dpad_right;

            // ---- mecanismos ----
            shooter.setPIDF(v[1], v[2], v[3], v[4]);
            shooter.Activate(ligado, v[0]);
            midTake.run(ligado);
            gate.ShooterIsWorking(gateAberto);
            feeder.activate(false, gamepad1.right_trigger > 0.5);
            if (ligado) hood.forceDown();

            // ---- medicao ----
            double vel = shooter.getVelocity();
            double erro = ligado ? v[0] - vel : 0;
            if (ligado) {
                somaErro += Math.abs(erro); soma += vel; soma2 += vel * vel; n++;
            }
            if (janela.seconds() >= 1.0) {
                if (n > 2) {
                    erroMedio = somaErro / n;
                    double media = soma / n;
                    oscilacao = Math.sqrt(Math.max(0, soma2 / n - media * media));
                } else {
                    erroMedio = oscilacao = Double.NaN;
                }
                somaErro = soma = soma2 = 0; n = 0;
                janela.reset();
            }
            boolean pronto = ligado && Math.abs(erro) < TOL_PRONTO;

            // ---- telemetria ----
            telemetry.addLine("====== SHOOTER PIDF (manual) ======");
            telemetry.addData("Shooter (A)", ligado ? "LIGADO" : "desligado");
            for (int k = 0; k < NOMES.length; k++) {
                String marca = k == sel ? ">>" : "  ";
                String extra = k == 0
                        ? String.format(Locale.US, " ticks/s  (%.0f RPM)", Shooter.ticksToRpm(v[0]))
                        : "";
                telemetry.addLine(String.format(Locale.US, "%s %-4s = %8.3f%s", marca, NOMES[k], v[k], extra));
            }
            telemetry.addData("Passo", "%.3f   (LB /10 | RB x10)", passo);
            telemetry.addLine("------------- MEDIDO -------------");
            telemetry.addData("Velocidade", "%.0f ticks/s  (%.0f RPM)", vel, Shooter.ticksToRpm(vel));
            telemetry.addData("Sem filtro", "%.0f ticks/s", shooter.getRawVelocityTicks());
            telemetry.addData("Erro agora", "%+.0f ticks/s  (%+.1f%%)", erro, v[0] > 0 ? 100 * erro / v[0] : 0);
            telemetry.addData("Erro medio 1s", "%.1f ticks/s", erroMedio);
            telemetry.addData("Oscilacao 1s", "%.1f ticks/s  (menor = mais estavel)", oscilacao);
            telemetry.addData("PRONTO p/ atirar", pronto ? "SIM" : "nao");
            telemetry.addData("Potencia", "shooter %.3f | midTake %.3f%s",
                    shooter.getControlPower(), midTake.getAssistPower(),
                    shooter.getControlPower() >= 0.999 ? "  << NO MAXIMO" : "");
            telemetry.addData("Bateria", "%.2f V  (fator %.3f)", shooter.getBatteryVolts(), shooter.getBatteryFactor());
            telemetry.addData("Gate (X) / Feeder (RT)", "%s / %s",
                    gateAberto ? "ABERTO" : "fechado", gamepad1.right_trigger > 0.5 ? "ATIRANDO" : "parado");
            telemetry.addLine("------------- COPIAR -------------");
            telemetry.addLine(String.format(Locale.US,
                    "kP = %.3f; kI = %.3f; kD = %.3f; kF = %.3f;", v[1], v[2], v[3], v[4]));
            telemetry.addLine("A liga | <> escolhe | ^v muda | LB/RB passo | X gate | RT feeder | B padrao");
            telemetry.update();
        }

        shooter.Activate(false, 0);
        midTake.run(false);
        feeder.activate(false, false);
        gate.ShooterIsWorking(false);
        hood.stop();
    }
}
