package org.firstinspires.ftc.teamcode.Mech;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Servo linear da rampa: fechado com o shooter desligado, abre quando ele chega na velocidade. */
public class Gate {

    // Posições (ajuste aqui)
    public static double OPEN = 0.7, CLOSED = 0;

    private final ServoImplEx servo;
    private boolean open = false;

    public Gate(HardwareMap hardwareMap) {
        servo = hardwareMap.get(ServoImplEx.class, "gateServo");
        // faixa de pulso do servo linear goBILDA (0 = 1050us, 1 = 1950us)
        servo.setPwmRange(new PwmControl.PwmRange(1050, 1950));
    }

    /** Chame todo loop. Depois de aberta, fica aberta até o shooter desligar. */
    public void update(boolean shooterOn, boolean atSpeed) {
        if (!shooterOn) {
            open = false;
        } else if (atSpeed) {
            open = true;
        }
        servo.setPosition(open ? OPEN : CLOSED);
    }

    public boolean isOpen() {
        return open;
    }
}
