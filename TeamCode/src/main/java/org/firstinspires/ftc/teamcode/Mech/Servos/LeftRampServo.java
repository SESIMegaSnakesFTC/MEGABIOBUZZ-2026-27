package org.firstinspires.ftc.teamcode.Mech.Servos;


import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class LeftRampServo {

    private Servo leftRampServo;
    float Open = 1.2f, Closed = 0.79f;

    public void init(HardwareMap hardwareMap){

        leftRampServo = hardwareMap.get(Servo.class, "leftRampServo");
        leftRampServo.setDirection(Servo.Direction.REVERSE);
        leftRampServo.setPosition(Closed);
    }

    public void Position(boolean RB_ON){leftRampServo.setPosition(RB_ON ? Open : Closed); }
}
