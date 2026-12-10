package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;

/*
 * Diagnostico do HOOD (servo + encoder + sentido), em 3 passos:
 *
 * 1) STICK ESQUERDO (gamepad1, cima/baixo) = potencia direta no servo, sem PID.
 *    - O hood mexe?            NAO -> problema no SERVO (config "hoodServo", cabo, porta, modo CR).
 *    - "encoder" muda?         NAO -> problema no ENCODER (cabo na porta do FEEDER).
 *    - Stick pra CIMA e o encoder SOBE? NAO (desce) -> REVERSED = true no HoodServo.
 *    - Qual potencia minima faz ele sair do lugar? -> valor de KS no HoodServo.
 * 2) A = liga/desliga o modo PID. dpad cima/baixo = alvo +-25 ticks. Ele tem que ir e parar no alvo.
 * 3) X = inverte REVERSED aqui (para testar sem recompilar).
 * 4) CURSO: leve o hood ao angulo mais BAIXO e aperte B; ao mais ALTO e aperte Y.
 *    A telemetria mostra os valores prontos para o HoodAim.java.
 */
@TeleOp(name = "HoodTeste", group = "Testes")
public class HoodTeste extends LinearOpMode {

    @Override
    public void runOpMode() {
        HoodServo hood = new HoodServo();
        Feeder feeder = new Feeder();
        hood.init(hardwareMap);
        feeder.init(hardwareMap);

        telemetry.addLine("Stick esquerdo = potencia direta. A = modo PID. X = inverte sentido.");
        telemetry.update();
        waitForStart();

        boolean pid = false, lastA = false, lastX = false, lastUp = false, lastDn = false;
        double alvo = feeder.getHoodPos();
        double startPos = alvo;
        double minPotMexeu = Double.NaN;
        double tickBaixo = Double.NaN, tickAlto = Double.NaN;
        double lastPos = alvo;
        long lastMs = System.currentTimeMillis();
        double vel = 0;

        while (opModeIsActive()) {
            double pos = feeder.getHoodPos();
            long now = System.currentTimeMillis();
            if (now > lastMs) {
                vel += 0.3 * ((pos - lastPos) / ((now - lastMs) / 1000.0) - vel);
            }
            lastPos = pos;
            lastMs = now;

            if (gamepad1.a && !lastA) { pid = !pid; alvo = pos; hood.stop(); }
            lastA = gamepad1.a;
            if (gamepad1.x && !lastX) { HoodServo.REVERSED = !HoodServo.REVERSED; hood.stop(); }
            lastX = gamepad1.x;

            double pot = 0;
            if (pid) {
                if (gamepad1.dpad_up && !lastUp) alvo += 25;
                if (gamepad1.dpad_down && !lastDn) alvo -= 25;
                hood.hoodAjust(alvo, pos);
                pot = hood.getPower();
            } else {
                pot = -gamepad1.left_stick_y;
                if (Math.abs(pot) < 0.03) pot = 0;
                hood.setRawPower(pot);
                // menor potencia em que o encoder andou de verdade
                if (Math.abs(vel) > 30 && pot != 0
                        && (Double.isNaN(minPotMexeu) || Math.abs(pot) < minPotMexeu)) {
                    minPotMexeu = Math.abs(pot);
                }
            }
            lastUp = gamepad1.dpad_up;
            lastDn = gamepad1.dpad_down;

            String sentido = "-";
            if (Math.abs(pot) > 0.1 && Math.abs(vel) > 30) {
                sentido = (pot > 0) == (vel > 0) ? "CERTO" : "INVERTIDO (aperte X ou REVERSED=true)";
            }

            // Curso do hood: leve com o stick ate o angulo MAIS BAIXO e aperte B; ate o MAIS ALTO e aperte Y
            if (gamepad1.b) tickBaixo = pos;
            if (gamepad1.y) tickAlto = pos;

            telemetry.addData("Modo", pid ? "PID (dpad = alvo)" : "DIRETO (stick esquerdo)");
            telemetry.addData("Potencia", "%.2f", pot);
            telemetry.addData("Encoder", "%.0f  (andou %.0f desde o start)", pos, pos - startPos);
            telemetry.addData("Velocidade", "%.0f ticks/s", vel);
            telemetry.addData("Sentido", sentido);
            telemetry.addData("REVERSED", HoodServo.REVERSED);
            telemetry.addData("Pot minima que mexeu", "%.2f  (use em KS)", minPotMexeu);
            if (pid) telemetry.addData("Alvo / erro", "%.0f / %.0f   %s", alvo, alvo - pos, hood.getStatus());
            telemetry.addData("Hood BAIXO (B) / ALTO (Y)", "%.0f / %.0f", tickBaixo, tickAlto);
            if (!Double.isNaN(tickBaixo) && !Double.isNaN(tickAlto)) {
                // angulo alto = perto da hive; baixo = longe. Margem de 5% para nao bater no batente.
                double m = 0.05 * Math.abs(tickAlto - tickBaixo);
                double lo = Math.min(tickBaixo, tickAlto) + m, hi = Math.max(tickBaixo, tickAlto) - m;
                double perto = tickAlto > tickBaixo ? hi : lo, longe = tickAlto > tickBaixo ? lo : hi;
                telemetry.addLine("Colocar no HoodAim.java:");
                telemetry.addLine(String.format(java.util.Locale.US,
                        "hoodMinTicks = %.0f, hoodMaxTicks = %.0f", lo, hi));
                telemetry.addLine(String.format(java.util.Locale.US,
                        "hoodNearTicks = %.0f, hoodFarTicks = %.0f", perto, longe));
            }
            telemetry.update();
        }
        hood.stop();
    }
}
