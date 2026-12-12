package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Feeder {



    private DcMotor feeder;
    ElapsedTime timer = new ElapsedTime();


    public void init(HardwareMap hardwareMap){

        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        feeder.setDirection(DcMotor.Direction.REVERSE);
        
    }

    public void activate(boolean LB, boolean RB){

        if (RB){
            feeder.setPower(0.6);
        }
        else if (LB){
            feeder.setPower(-0.4967);
        }

        else feeder.setPower(0);

        //Nota de repúdio -> O problema de mecânica está sendo mitigado pela programação
        //Porém faz o robô elevar o gasto energético
    }
    public void ActivateToShoot(boolean RT_ON){
        feeder.setPower(RT_ON ? 0.63 : 0);
    }
    public void activateAuto(boolean LB, boolean RB){
        if (RB){
            feeder.setPower(0.7677);
        }
        else if (LB){
            feeder.setPower(-0.4967);
        }

        else feeder.setPower(0);
    }

}
