package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;



public class GateServo {

    // >>> Testing <<<

    //Has to be another class
    double openPos   = 0.7;
    double closedPos = 0;

    private boolean GateOpen = false;
    private Servo gateServo;

    public void init(HardwareMap hardwareMap){

        gateServo = hardwareMap.get(Servo.class, "gateServo");
        gateServo.setPosition(closedPos);

    }
    public void ShooterIsWorking(boolean shooterON){
        // >>> Chamar junto com o shooter <<<

        gateServo.setPosition(shooterON ? openPos : closedPos);
        GateOpen = shooterON;
    }

    public boolean gateOpen(){
        return GateOpen;
    }

}
