package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Motor auxiliar do conjunto mecanicamente ligado ao shooter. */
public class MidTake {

    public static double DEFAULT_ASSIST_POWER = 0.20;
    private DcMotorEx midtake;
    private double assistPower = DEFAULT_ASSIST_POWER;

    public void init(HardwareMap hardwareMap) {
        midtake = hardwareMap.get(DcMotorEx.class, "midTake");
        midtake.setDirection(DcMotorEx.Direction.FORWARD);
        midtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        midtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void spin(boolean RBp1, boolean Yp2) {
        setAssistPower(RBp1 || Yp2 ? DEFAULT_ASSIST_POWER : 0);
    }

    /** Mantem a assinatura antiga; sem encoder proprio, P/I/D/F de hub nao controlam RPM. */
    public void Activate(boolean on, double P, double F, double I, double D, double rpm) {
        setAssistPower(on ? DEFAULT_ASSIST_POWER : 0);
    }

    public void Tune(double P, double I, double D, double F, double rpm) {
        setAssistPower(rpm > 0 ? DEFAULT_ASSIST_POWER : 0);
    }

    public void DualTune(double P, double I, double D, double F, double rpm,
                         double potence, boolean mode, boolean ligar) {
        if (mode) setAssistPower(rpm > 0 ? DEFAULT_ASSIST_POWER : 0);
        else setAssistPower(ligar ? 0 : potence);
    }

    public void setAssistPower(double power) {
        assistPower = Math.max(0, Math.min(1, power));
        midtake.setPower(assistPower);
    }

    /** Usa a mesma saída PF do shooter com o TBE como feedback comum. */
    public void followShooter(boolean on, double shooterPower) {
        setAssistPower(on ? shooterPower : 0);
    }

    public void girar(boolean GIRAR){
        midtake.setPower(GIRAR ? 1 : 0);
    }

    public double getAssistPower() {
        return assistPower;
    }

    public void runWithout(boolean on, double power) {
        setAssistPower(on ? power : 0);
    }
}
