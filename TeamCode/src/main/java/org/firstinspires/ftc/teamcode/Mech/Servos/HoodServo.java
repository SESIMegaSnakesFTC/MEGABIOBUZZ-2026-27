package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** Hood por servo posicional; alvo e posicao ficam entre 0 e 1. */
public class HoodServo {

    private Servo hoodServo;
    private double lastPosition = Double.NaN;

    public void init(HardwareMap hwMap) {
        hoodServo = hwMap.get(Servo.class, "hoodServo");
    }

    /** Define o alvo; NaN mantem a ultima posicao enviada. */
    public void goToFraction(double position) {
        if (Double.isNaN(position)) return;
        position = clamp(position, 0, 1);
        if (Double.isNaN(lastPosition) || Math.abs(position - lastPosition) >= 0.002) {
            hoodServo.setPosition(position);
            lastPosition = position;
        }
    }

    /** Compatibilidade com os nomes usados na tabela de tiro. */
    public void hoodAjust(double position) {
        goToFraction(position);
    }

    public double getPosition() {
        return lastPosition;
    }

    /** Servo posicional mantem o ultimo alvo quando o OpMode termina. */
    public void stop() {
        // Sem comando: o servo continua segurando a posicao.
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
