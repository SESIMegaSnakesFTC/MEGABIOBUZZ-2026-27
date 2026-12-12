package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RightRampServo {

    private Servo rightRampServo;
    float Open = 0.4f, Closed = 0.6367f;

    public void init(HardwareMap hardwareMap){

        rightRampServo = hardwareMap.get(Servo.class, "rightRampServo");
        rightRampServo.setDirection(Servo.Direction.REVERSE);

    }


    public void Position(boolean LB_ON){ rightRampServo.setPosition(LB_ON ? Open : Closed); }

}
