package org.firstinspires.ftc.teamcode.Mech.SecondaryMech;

public class TurnOn_TurnOff {


    public static boolean IsActivate(boolean CurrentPressed,
                              boolean LastPressed,
                              boolean Status){

        if (CurrentPressed && !LastPressed){
            return !Status;
        }
        return Status;
    }
}
