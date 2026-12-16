package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Limelight {

    //MEDIDAS

    final double H_HIVE = 110;
    final double H_CAM = 0;
    final double InitialAngle = 55;


    Limelight3A limelight;
    private int pipeline = -1;

    public void init(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
    }

    public void TurnON(boolean red, boolean sideUp){
        limelight.setPollRateHz(90);
        limelight.start();
        setSide(red, sideUp);
    }

    private void setSide(boolean RED, boolean HiveIsSideUp){
       int i = RED ? (HiveIsSideUp ? 1 : 0) : (HiveIsSideUp ? 2 : 3);
       if (i == pipeline) return;
       limelight.pipelineSwitch(i);
       pipeline = i;
       // ==> Evita rodar o comando várias vezes sem motivo
    }

    private LLResult getResult(){
        return limelight.getLatestResult();
    }
}
