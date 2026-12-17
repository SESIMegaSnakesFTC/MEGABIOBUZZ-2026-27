package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MidTake {
    DcMotor midtake;


    public void init(HardwareMap hardwareMap){
        midtake = hardwareMap.get(DcMotor.class, "midTake");
        midtake.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    //Considerando que vai manter a lógica do midtake -> talvez seja necessário mudar
    public void spin(boolean RT_ON){
            midtake.setPower(RT_ON ? 0.767 : 0);
    }
}
