package org.firstinspires.ftc.teamcode.Mech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Motor com controle de velocidade pelo próprio encoder (28 ticks/volta).
 * Usado pelo shooter e pelo midtake, cada um com os seus ganhos kP e kF.
 */
class VelocityMotor {

    private static final double HUB_SCALE = 32767;
    private static final long SAMPLE_NS = 25_000_000L;   // janela de medição
    private static final double FILTER = 0.35;

    private final DcMotorEx motor;
    private final VoltageSensor battery;

    private double velocity = 0;
    private double power = 0;
    private int lastPosition;
    private long lastSampleNs;

    VelocityMotor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        battery = hardwareMap.voltageSensor.iterator().next();
        lastPosition = motor.getCurrentPosition();
        lastSampleNs = System.nanoTime();
    }

    /** Chame todo loop. target em ticks/s; 0 = parado. */
    void run(double target, double kP, double kF) {
        measure();

        double output = 0;
        if (target > 0) {
            double feedforward = kF * target * Shooter.NOMINAL_VOLTS / battery.getVoltage();
            output = (feedforward + kP * (target - velocity)) / HUB_SCALE;
        }
        power = Math.max(0, Math.min(1, output));
        motor.setPower(power);
    }

    private void measure() {
        long now = System.nanoTime();
        long elapsed = now - lastSampleNs;
        if (elapsed < SAMPLE_NS) return;

        int position = motor.getCurrentPosition();
        double measured = Math.abs(position - lastPosition) * 1e9 / elapsed;
        velocity += FILTER * (measured - velocity);

        lastPosition = position;
        lastSampleNs = now;
    }

    /** Potência fixa, sem controle de velocidade (0 = parado). */
    void runPower(double fixedPower) {
        measure();
        power = Math.max(0, Math.min(1, fixedPower));
        motor.setPower(power);
    }

    double getCurrentAmps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    double getVelocity() {
        return velocity;
    }

    double getPower() {
        return power;
    }
}
