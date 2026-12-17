package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.Gate;
import org.firstinspires.ftc.teamcode.Mech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.Shooter;

/**
 * Teste 1: igual ao Tuning Shooter, mas o midtake fica em stall (potência fixa,
 * sem controle de velocidade) o tempo todo que o shooter estiver ligado.
 *
 * Gamepad 1 (shooter):
 *   RT                      liga/desliga os dois
 *   D-pad cima/baixo        RPM alvo
 *   D-pad direita/esquerda  kP (0,25 por clique)
 *   LB / LT                 kF sobe / desce
 *   RB / Y                  feeder, igual ao Teleop
 *
 * Gamepad 2 (midtake):
 *   D-pad cima/baixo        potência do stall (0,05 por clique)
 */
@TeleOp(name = "Teste 1", group = "Testes")
public class Teste1 extends LinearOpMode {

    private static final double RPM_STEP = 50;
    private static final double KP_STEP = 0.25;
    private static final double KF_STEP = 0.5;
    private static final double POWER_STEP = 0.05;
    private static final double TICKS_PER_REV = 28;

    // estado anterior dos botões: [0]=cima [1]=baixo [2]=direita [3]=esquerda [4]=LB [5]=LT
    private final boolean[] last1 = new boolean[6];
    private final boolean[] last2 = new boolean[2];

    @Override
    public void runOpMode() {
        Shooter shooter = new Shooter(hardwareMap);
        MidTake midTake = new MidTake(hardwareMap);
        Gate gate = new Gate(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);

        // Configuração inicial (RPM do motor na tela)
        Shooter.kP = 6;
        Shooter.kF = 13;
        double shooterRpm = 1275;
        double stallPower = 0.20;

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("Teste 1 pronto - aperte START (play)");
            telemetry.addData("Shooter  RPM alvo / kP / kF", "%.0f / %.2f / %.1f",
                    shooterRpm, Shooter.kP, Shooter.kF);
            telemetry.addData("Midtake  potencia do stall", "%.2f", stallPower);
            telemetry.update();
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            boolean[] now1 = {gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_right,
                    gamepad1.dpad_left, gamepad1.left_bumper, gamepad1.left_trigger > 0.5};
            boolean[] now2 = {gamepad2.dpad_up, gamepad2.dpad_down};

            if (pressed(now1, last1, 0)) shooterRpm = Math.min(6000, shooterRpm + RPM_STEP);
            if (pressed(now1, last1, 1)) shooterRpm = Math.max(0, shooterRpm - RPM_STEP);
            if (pressed(now1, last1, 2)) Shooter.kP += KP_STEP;
            if (pressed(now1, last1, 3)) Shooter.kP = Math.max(0, Shooter.kP - KP_STEP);
            if (pressed(now1, last1, 4)) Shooter.kF += KF_STEP;
            if (pressed(now1, last1, 5)) Shooter.kF = Math.max(0, Shooter.kF - KF_STEP);

            if (pressed(now2, last2, 0)) stallPower = Math.min(1, stallPower + POWER_STEP);
            if (pressed(now2, last2, 1)) stallPower = Math.max(0, stallPower - POWER_STEP);

            System.arraycopy(now1, 0, last1, 0, 6);
            System.arraycopy(now2, 0, last2, 0, 2);

            shooter.setTarget(shooterRpm * TICKS_PER_REV / 60);
            shooter.update(gamepad1.right_trigger > 0.5, false, false);
            midTake.followWithPower(shooter, stallPower);
            gate.update(shooter.isOn(), shooter.atSpeed());
            feeder.run(gamepad1.right_bumper, gamepad1.y);

            double shooterMeasured = shooter.getVelocity() * 60 / TICKS_PER_REV;

            telemetry.addData("Shooter (RT)", shooter.isOn() ? "LIGADO" : "desligado");
            telemetry.addLine();
            telemetry.addLine("SHOOTER (gamepad 1)");
            telemetry.addData("RPM alvo / medido", "%.0f / %.0f", shooterRpm, shooterMeasured);
            telemetry.addData("Erro", "%.0f", shooterRpm - shooterMeasured);
            telemetry.addData("kP / kF", "%.2f / %.1f", Shooter.kP, Shooter.kF);
            telemetry.addData("Potencia", "%.2f", shooter.getPower());
            telemetry.addLine();
            telemetry.addLine("MIDTAKE EM STALL (gamepad 2)");
            telemetry.addData("Potencia do stall", "%.2f", stallPower);
            telemetry.addData("RPM medido", "%.0f", midTake.getRpm());
            telemetry.addData("Corrente", "%.2f A", midTake.getCurrentAmps());
            telemetry.addLine();
            telemetry.addData("Anotar shooter", "TARGET=%.0f kP=%.2f kF=%.1f",
                    shooterRpm * TICKS_PER_REV / 60, Shooter.kP, Shooter.kF);
            telemetry.addData("Anotar midtake", "potencia stall=%.2f", stallPower);
            telemetry.update();
        }
    }

    private static boolean pressed(boolean[] now, boolean[] last, int i) {
        return now[i] && !last[i];
    }
}
