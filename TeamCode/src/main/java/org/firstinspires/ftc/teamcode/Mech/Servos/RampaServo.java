package org.firstinspires.ftc.teamcode.Mech.Servos;

import android.graphics.Path;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class RampaServo {

    Servo rightServo, leftServo;

    private boolean Open = false;
    //VALUES FOR POSES
    private final double left_open = 1, left_closed = 0.797;
    private final double right_open = 0.4, right_closed=0.8;


    public void init(HardwareMap hardwareMap){
        rightServo = hardwareMap.get(Servo.class, "rightRampServo");
        leftServo = hardwareMap.get(Servo.class, "leftRampServo");
        rightServo.setDirection(Servo.Direction.REVERSE);
        leftServo.setDirection(Servo.Direction.REVERSE);
        open(false);
    }

    public void open(boolean open){
        rightServo.setPosition(open ? right_open : right_closed);
        leftServo.setPosition(open ? left_open : left_closed);
        Open = open;
    }



    //Return the current pose of ramp
    public boolean IsOpen(){
        return Open;
    }
}
