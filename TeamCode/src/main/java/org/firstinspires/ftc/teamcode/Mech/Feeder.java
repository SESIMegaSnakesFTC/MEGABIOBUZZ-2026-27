package org.firstinspires.ftc.teamcode.Mech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Feeder {

    // Potências (ajuste aqui)
    public static double FORWARD_POWER = 1.0;
    public static double REVERSE_POWER = -0.4967;

    private final DcMotor feeder;

    public Feeder(HardwareMap hardwareMap) {
        feeder = hardwareMap.get(DcMotor.class, "feeder");
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feeder.setDirection(DcMotor.Direction.REVERSE);
    }

    /** Chame todo loop: gira só enquanto o botão está segurado. */
    public void run(boolean forward, boolean reverse) {
        if (forward) {
            feeder.setPower(FORWARD_POWER);
        } else if (reverse) {
            feeder.setPower(REVERSE_POWER);
        } else {
            feeder.setPower(0);
        }
    }
}
