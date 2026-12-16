package org.firstinspires.ftc.teamcode.energy;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Diagnostico passivo: nao comanda motores. Para medir andando, integrar no TeleOp da equipe. */
@Disabled
@TeleOp(name = "Monitor de energia", group = "Diagnostics")
public class EnergyMonitor extends LinearOpMode {
    @Override public void runOpMode() throws InterruptedException {
        try (PowerRecorder recorder = new PowerRecorder(hardwareMap, "EnergyMonitor")) {
            while (opModeInInit()) {
                recorder.sample("INIT");
                recorder.addLiveTelemetry(telemetry);
                telemetry.update();
                idle();
            }
            waitForStart();
            while (opModeIsActive()) {
                recorder.sample("RUN");
                recorder.addLiveTelemetry(telemetry);
                telemetry.update();
                idle();
            }
        }
    }
}
