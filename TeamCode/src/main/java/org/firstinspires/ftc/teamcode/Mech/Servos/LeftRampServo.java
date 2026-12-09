package org.firstinspires.ftc.teamcode.Mech.Servos;


import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class LeftRampServo {

    private Servo leftRampServo;
    float Open = 1.2f, Closed = 0.73f;

    public void init(HardwareMap hardwareMap){

        leftRampServo = hardwareMap.get(Servo.class, "leftRampServo");
        leftRampServo.setDirection(Servo.Direction.REVERSE);

    }

    public void Position(boolean LB_ON){leftRampServo.setPosition(LB_ON ? Open : Closed); }
}
