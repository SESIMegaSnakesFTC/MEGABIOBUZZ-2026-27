package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RightRampServo {

    private Servo rightRampServo;
    float Open = 0.6f, Closed = 0.8f;

    public void init(HardwareMap hardwareMap){

        rightRampServo = hardwareMap.get(Servo.class, "rightRampServo");
        rightRampServo.setDirection(Servo.Direction.REVERSE);
        rightRampServo.setPosition(Closed);
    }


    public void Position(boolean LB_ON){ rightRampServo.setPosition(LB_ON ? Open : Closed); }

}
