package org.firstinspires.ftc.teamcode.Mech.SecondaryMech;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;

public class StoragePosition {
    /*This is a class to just storage the last Pose of our autonomous
    -> Is a security way to prevent unregular positions at arena
    */
    public static Pose LastPose = null;
    public static HiveTracking.Alliance alliance = null;
    public static Double turretDeg = null;   // angulo da turret no fim do autonomo
}
