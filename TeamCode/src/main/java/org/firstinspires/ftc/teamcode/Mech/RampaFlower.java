package org.firstinspires.ftc.teamcode.Mech;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RampaFlower {

    // Nomes na configuração do robô
    private static final String LEFT_NAME = "leftRampServo";
    private static final String RIGHT_NAME = "rightRampServo";

    // Posições (ajuste aqui)
    public static double LEFT_OPEN = 1.0, LEFT_CLOSED = 0.797;
    public static double RIGHT_OPEN = 0.4, RIGHT_CLOSED = 0.8;

    private final Servo left;
    private final Servo right;
    private boolean open = false;
    private boolean lastButton = false;

    public RampaFlower(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, LEFT_NAME);
        right = hardwareMap.get(Servo.class, RIGHT_NAME);
        left.setDirection(Servo.Direction.REVERSE);
        right.setDirection(Servo.Direction.REVERSE);
        set(false);
    }

    /** Chame todo loop com o botão: cada aperto alterna aberta/fechada. */
    public void toggle(boolean button) {
        if (button && !lastButton) {
            set(!open);
        }
        lastButton = button;
    }

    public void set(boolean open) {
        this.open = open;
        left.setPosition(open ? LEFT_OPEN : LEFT_CLOSED);
        right.setPosition(open ? RIGHT_OPEN : RIGHT_CLOSED);
    }

    public boolean isOpen() {
        return open;
    }
}
