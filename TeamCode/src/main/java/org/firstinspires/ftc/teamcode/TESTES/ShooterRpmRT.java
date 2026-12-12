package org.firstinspires.ftc.teamcode.TESTES;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;

/**
 * RT liga/desliga o shooter no RPM alvo.
 * O RPM e medido pelo Through Bore (porta do motor "shooter"), que le o eixo
 * comum dos dois motores (shooter + midTake ligados por corrente).
 * O controle PF calcula UMA potencia e ela vai igual para os dois motores.
 *
 * dpad cima/baixo: +/- 50 RPM | dpad direita/esquerda: +/- 250 RPM
 */

@Disabled
@TeleOp(name = "ShooterRpmRT", group = "TESTES")
public class ShooterRpmRT extends LinearOpMode {

    public static double TARGET_RPM = 3000;
    public static double RPM_TOLERANCE = 100;   // "pronto pra atirar" dentro desta faixa

    @Override
    public void runOpMode() {
        Shooter shooter = new Shooter();
        MidTake midTake = new MidTake();
        TurnOn_TurnOff button = new TurnOn_TurnOff();

        shooter.init(hardwareMap);
        midTake.init(hardwareMap);

        boolean rtOn = false, lastRT = false;
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;
        double targetRpm = TARGET_RPM;

        telemetry.addLine("Pronto. RT liga/desliga o shooter.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // RT: toggle liga/desliga
            boolean rt = gamepad1.right_trigger > 0.5;
            rtOn = button.IsActivate(rt, lastRT, rtOn);
            lastRT = rt;

            // Ajuste do alvo pelo dpad (borda de subida)
            if (gamepad1.dpad_up && !lastUp)       targetRpm += 50;
            if (gamepad1.dpad_down && !lastDown)   targetRpm -= 50;
            if (gamepad1.dpad_right && !lastRight) targetRpm += 250;
            if (gamepad1.dpad_left && !lastLeft)   targetRpm -= 250;
            targetRpm = Math.max(0, Math.min(6000, targetRpm));
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;

            // Os dois motores recebem o alvo em ticks/s e usam PIDF do hub.
            shooter.Activate(rtOn, Shooter.rpmToTicks(targetRpm));   // Activate usa ticks/s do motor
            midTake.run(rtOn);

            double rpm = Math.abs(shooter.getVelocityRpm());
            boolean pronto = rtOn && Math.abs(targetRpm - rpm) < RPM_TOLERANCE;

            telemetry.addData("Shooter", rtOn ? "LIGADO" : "desligado");
            telemetry.addData("RPM alvo", "%.0f", targetRpm);
            telemetry.addData("RPM Through Bore", "%.0f", rpm);
            telemetry.addData("Erro", "%.0f", targetRpm - rpm);
            telemetry.addData("Pronto", pronto);
            telemetry.addData("Potencia", "shooter=%.3f | midTake=%.3f",
                    shooter.getControlPower(), midTake.getAssistPower());
            telemetry.addData("Bateria", "%.2f V (fator %.3f)",
                    shooter.getBatteryVolts(), shooter.getBatteryFactor());
            telemetry.update();
        }

        shooter.Activate(false, 0);
        midTake.run(false);
    }
}
