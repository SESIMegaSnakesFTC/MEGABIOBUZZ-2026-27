package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {

    ElapsedTime timeReadVolt = new ElapsedTime();


    //  Shooter && Battery

    VoltageSensor battery;
    DcMotorEx shooter;

    //  Coefficients

            // Medir
    private final double P = 3;
    private final double F = 7;
    private double K_v = 0.0067;
    private final double Volt_med = 13.24;


    private double BatteryValue;
    private double lastBatteryValue;



    public void init(HardwareMap hardwareMap) {

        battery = hardwareMap.voltageSensor.iterator().hasNext()
        ? hardwareMap.voltageSensor.iterator().next()
        : null;

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD); //Ver depois
        shooter.setVelocityPIDFCoefficients(P, 0,0, F);
        timeReadVolt.reset();


    }

    public void Shoot(boolean RT_ON, double targetVelocity){

        // Reading battery voltage
        if(timeReadVolt.milliseconds() > 150){
            BatteryValue = battery != null ? battery.getVoltage()
                    : lastBatteryValue;
            lastBatteryValue = BatteryValue;
            timeReadVolt.reset();
        }

        if (Math.abs(F_calculate() - F) > 0.3) shooter.setVelocityPIDFCoefficients(P,0,0, F_calculate());

        shooter.setVelocity(RT_ON ? targetVelocity : 0);
    }


    //for debug ngl -> that sounds good for me
    public double GetBattery(){
        return BatteryValue;
    }

    private double F_calculate(){
        return F + Math.abs(Volt_med - BatteryValue) * K_v;
    }
}
