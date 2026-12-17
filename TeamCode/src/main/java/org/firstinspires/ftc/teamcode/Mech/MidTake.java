package org.firstinspires.ftc.teamcode.Mech;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Midtake: liga junto com o shooter, com alvo, kP e kF próprios. */
public class MidTake {

    // Ajuste aqui (alvo em ticks/s do motor)
    public static double TARGET = 1295;
    public static double kP = 40, kF = 15.5;     // mesma escala do PIDF do hub

    private double target = TARGET;

    private final VelocityMotor motor;

    public MidTake(HardwareMap hardwareMap) {
        motor = new VelocityMotor(hardwareMap, "midTake", DcMotorSimple.Direction.REVERSE);
    }

    /** Chame todo loop: liga e desliga junto com o shooter. */
    public void follow(Shooter shooter) {
        motor.run(shooter.isOn() ? target : 0, kP, kF);
    }

    /** Define o alvo em ticks/s do motor. */
    public void setTarget(double ticksPerSec) {
        target = Math.max(0, Math.min(2800, ticksPerSec));
    }

    /** Potência fixa (sem controle de velocidade) enquanto o shooter estiver ligado. */
    public void followWithPower(Shooter shooter, double power) {
        motor.runPower(shooter.isOn() ? power : 0);
    }

    public double getCurrentAmps() {
        return motor.getCurrentAmps();
    }

    public double getRpm() {
        return motor.getVelocity() * 60 / 28;
    }

    public double getPower() {
        return motor.getPower();
    }
}
