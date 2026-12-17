package org.firstinspires.ftc.teamcode.Mech;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Shooter: liga/desliga e alvo de velocidade. O controle fica em VelocityMotor. */
public class Shooter {

    // Ajuste aqui (alvo em ticks/s do motor). O midtake tem os próprios valores em MidTake.java.
    public static double TARGET = 1295;
    public static double STEP = 20;              // quanto o D-pad muda o alvo
    public static double kP = 40, kF = 15.5;     // mesma escala do PIDF do hub
    public static double NOMINAL_VOLTS = 13.25;  // compensação de bateria
    public static double READY_FRACTION = 0.95;  // fração do alvo para considerar "no máximo"

    private static final double MAX_TARGET = 2800;   // 6000 RPM

    private final VelocityMotor motor;

    private boolean on = false;
    private boolean lastToggle = false, lastUp = false, lastDown = false;
    private double target = TARGET;

    public Shooter(HardwareMap hardwareMap) {
        motor = new VelocityMotor(hardwareMap, "shooter", DcMotorSimple.Direction.FORWARD);
    }

    /** Chame todo loop: toggle liga/desliga, up/down ajustam a velocidade. */
    public void update(boolean toggle, boolean up, boolean down) {
        if (toggle && !lastToggle) on = !on;
        if (up && !lastUp) setTarget(target + STEP);
        if (down && !lastDown) setTarget(target - STEP);
        lastToggle = toggle;
        lastUp = up;
        lastDown = down;

        motor.run(on ? target : 0, kP, kF);
    }

    public boolean isOn() {
        return on;
    }

    public boolean atSpeed() {
        return on && target > 0 && motor.getVelocity() >= target * READY_FRACTION;
    }

    /** Define o alvo em ticks/s do motor. */
    public void setTarget(double ticksPerSec) {
        target = Math.max(0, Math.min(MAX_TARGET, ticksPerSec));
    }

    public double getTarget() {
        return target;
    }

    public double getVelocity() {
        return motor.getVelocity();
    }

    public double getPower() {
        return motor.getPower();
    }
}
