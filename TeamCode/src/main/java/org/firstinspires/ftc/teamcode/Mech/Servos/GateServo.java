package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;


public class GateServo {

    // >>> Testing <<<

    //Has to be another class
    double openPos   = 0;
    double closedPos = 1;
    private ServoImplEx gateServo;

    public void init(HardwareMap hardwareMap){

        gateServo = hardwareMap.get(ServoImplEx.class, "gateServo");
        // servo linear goBILDA: fora dessa faixa ele ignora o pulso
        gateServo.setPwmRange(new PwmControl.PwmRange(1100, 2100));


    }
    public void ShooterIsWorking(boolean shooterON){
        // >>> Chamar junto com o shooter <<<
        gateServo.setPosition(shooterON ? openPos : closedPos);

    }


   /* public void Potence(boolean on, double time, boolean reverse){
        if (on && time < 2){

            if (reverse) gateServo.setPower(-1);
            else gateServo.setPower(1);

        }
        else gateServo.setPower(0);

    }*/

}
