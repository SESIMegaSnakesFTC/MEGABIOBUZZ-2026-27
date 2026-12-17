package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Autonomous.pedro.Constants;

public class Chassi {

    private Follower follower;


    public void init(HardwareMap hardwareMap){
        follower = Constants.create(hardwareMap);
        follower.update();
    }

    public PinpointLocalizer getLocalizer(){
        return (PinpointLocalizer) follower.localizer;
    }

}
