package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;


public class FieldCentric {
    private final Follower follower;
    private double offSetRad;

    public FieldCentric(Follower follower1){
        this.follower = follower1;
    }
    public void setForward(double headingRad){
        offSetRad = headingRad;
    }
    public void resetHeading(){ offSetRad = follower.pose().heading();}

    private DrivePowers powers(double x, double y, double rx){
        return ManualDrive.fieldCentric(x,y,rx,follower.pose().heading(), -offSetRad);
    }

    public void drive(double x, double y, double rx){
        follower.manual(powers(x,y,rx));
    }



}
