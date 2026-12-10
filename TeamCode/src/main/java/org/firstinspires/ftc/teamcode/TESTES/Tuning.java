package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;
import java.util.Locale;

@TeleOp(name = "TuningGeral", group = "Testes")
public class Tuning extends LinearOpMode {
    private static final double AVALIACAO_S = 2.5, ESTABILIZACAO_S = 0.7;
    private static final double[] PASSOS = {8, 1.5, 0.8};
    private final ElapsedTime timer = new ElapsedTime();

    @Override public void runOpMode() {
        Shooter shooter = new Shooter();
        MidTake midTake = new MidTake();
        Feeder feeder = new Feeder();
        HoodServo hood = new HoodServo();
        shooter.init(hardwareMap); midTake.init(hardwareMap); feeder.init(hardwareMap); hood.init(hardwareMap);

        double alvoRpm = 1300.0;
        double p = 64, i = 0, d = 5, f = 15.5, hoodPos = 0.5;
        double[] ganhos = {p, d, f}, melhor = ganhos.clone();
        double melhorErro = Double.POSITIVE_INFINITY, somaErro = 0, soma = 0, soma2 = 0;
        int n = 0, eixo = 0, direcao = 1, rodada = 0;
        boolean auto = false, motores = false, lastA = false, lastX = false;
        boolean lastUp = false, lastDown = false, lastUp2 = false, lastDown2 = false;
        boolean alimentando = false;
        String estado = "A inicia/para auto | X motores | RB feeder";
        waitForStart();
        while (opModeIsActive()) {
            boolean a = gamepad1.a && !lastA, x = gamepad1.x && !lastX;
            lastA = gamepad1.a; lastX = gamepad1.x;
            if (a) {
                auto = !auto; motores = true; soma = soma2 = somaErro = 0; n = 0;
                timer.reset(); estado = auto ? "Calibrando PIDF" : "Auto pausado";
            }
            if (x && !auto) motores = !motores;
            if (gamepad1.dpad_up && !lastUp) alvoRpm += 10;
            if (gamepad1.dpad_down && !lastDown) alvoRpm = Math.max(0, alvoRpm - 10);
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            if (gamepad2.dpad_up && !lastUp2) hoodPos = Math.min(1, hoodPos + 0.01);
            if (gamepad2.dpad_down && !lastDown2) hoodPos = Math.max(0, hoodPos - 0.01);
            lastUp2 = gamepad2.dpad_up; lastDown2 = gamepad2.dpad_down;

            if (auto || motores) {
                shooter.TuneRpm(p, i, d, f, alvoRpm);
                midTake.setAssistPower(MidTake.DEFAULT_ASSIST_POWER);
            } else { shooter.Activate(false, 0); midTake.setAssistPower(0); }
            alimentando = !auto && gamepad1.right_bumper;
            feeder.activate(false, alimentando);
            hood.goToFraction(hoodPos);

            double rpm = shooter.getVelocityRpm();
            if (auto && timer.seconds() >= ESTABILIZACAO_S) {
                double erro = Math.abs(alvoRpm - rpm);
                soma += rpm; soma2 += rpm * rpm; somaErro += erro; n++;
            }
            if (auto && timer.seconds() >= AVALIACAO_S) {
                if (n > 2) {
                    double mediaErro = somaErro / n;
                    if (mediaErro < melhorErro) {
                        melhorErro = mediaErro; melhor = new double[]{p, d, f};
                        estado = String.format(Locale.US, "Melhor: erro %.1f RPM", melhorErro);
                    } else {
                        p = melhor[0]; d = melhor[1]; f = melhor[2];
                        eixo++; direcao = 1;
                        if (eixo >= 3) { eixo = 0; rodada++; }
                    }
                    if (eixo == 0 && direcao == 1) { p = melhor[0]; d = melhor[1]; f = melhor[2]; }
                    double[] atual = {p, d, f};
                    atual[eixo] = Math.max(0, atual[eixo] + direcao * PASSOS[eixo]);
                    p = atual[0]; d = atual[1]; f = atual[2];
                }
                soma = soma2 = somaErro = 0; n = 0; timer.reset();
            }
            double media = n == 0 ? rpm : soma / n;
            double desvio = n < 2 ? 0 : Math.sqrt(Math.max(0, soma2 / n - media * media));
            telemetry.addData("Estado", estado);
            telemetry.addData("Auto", auto ? "ATIVO" : "parado; A inicia/retoma");
            telemetry.addData("Alvo / RPM TBE", "%.1f / %.1f", alvoRpm, rpm);
            telemetry.addData("Erro abs medio / desvio", "%.2f / %.2f RPM", n == 0 ? Math.abs(alvoRpm-rpm) : somaErro/n, desvio);
            telemetry.addData("PIDF", "P %.3f | I %.3f | D %.3f | F %.3f", p, i, d, f);
            telemetry.addData("Melhor erro / PIDF", "%.2f | %.3f, %.3f, %.3f", melhorErro, melhor[0], melhor[1], melhor[2]);
            telemetry.addData("Bateria", "%.2f V | fator %.3f", shooter.getBatteryVolts(), shooter.getBatteryFactor());
            telemetry.addData("MidTake assistencia", "%.2f", MidTake.DEFAULT_ASSIST_POWER);
            telemetry.addData("Hood posicao", "%.3f (G2 dpad up/down)", hoodPos);
            telemetry.addData("Feeder", alimentando ? "ATIVO (G1 RB)" : "parado");
            telemetry.addLine("G1 dpad RPM | A inicia/para busca | X motores | RB feeder");
            telemetry.addLine("G2 dpad up/down: hood +/− 0.01");
            telemetry.update();
        }
        feeder.activate(false, false); shooter.Activate(false, 0); midTake.setAssistPower(0); hood.stop();
    }
}
