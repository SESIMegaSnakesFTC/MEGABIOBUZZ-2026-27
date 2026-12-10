package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Feeder {



    private DcMotor feeder;


    public void init(HardwareMap hardwareMap){

        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        feeder.setDirection(DcMotor.Direction.REVERSE);
        
    }

    public void activate(boolean LB, boolean RB){
        activate(LB, RB, 1);
    }

    /** RB com potencia escolhida (ex.: tiro mais lento no autonomo). */
    public void activate(boolean LB, boolean RB, double rbPower){

        if (RB){
            feeder.setPower(rbPower);
        }
        else if (LB){
            feeder.setPower(-0.4967);
        }

        else feeder.setPower(0);

        //Nota de repúdio -> O problema de mecânica está sendo mitigado pela programação
        //Porém faz o robô elevar o gasto energético
    }

}
