package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class MidTake {

    // Mesmo eixo do shooter: so feedforward (P = D = 0). Com P proprio os dois PIDs brigam
    // (encoders nunca batem 100%) e a velocidade trava; quem corrige o erro e o shooter.
    public static double FOLLOW_P = 0, FOLLOW_D = 0, FOLLOW_F = 15.5;

    private DcMotorEx midtake;
    private double lastTuneP = -1, lastTuneI = -1, lastTuneD = -1, lastTuneF = -1;

    /** Compensacao de bateria: P, I, D e F multiplicados pelo fator da BatteryComp. */
    private final BatteryComp bat = new BatteryComp(null);
    private double lastK = -1;

    public void init(HardwareMap hardwareMap){

        midtake = hardwareMap.get(DcMotorEx.class, "midTake");
        midtake.setDirection(DcMotorEx.Direction.FORWARD);
        midtake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        midtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        midtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bat.init(hardwareMap);
        bat.update();

    }

    public void spin(boolean RBp1, boolean Yp2){
        Activate(RBp1 || Yp2, 60, 16.67, 0, 0, 1578);
    }

    /** Liga com PIDF compensado pela bateria. So manda coeficientes novos quando mudam (> 1%). */
    public void Activate(boolean ON, double P, double F, double I, double D, double rpm){

        bat.update();
        if (ON){
            double k = bat.factor();
            if (P != lastTuneP || I != lastTuneI || D != lastTuneD || F != lastTuneF
                    || Math.abs(k - lastK) > 0.01) {
                midtake.setVelocityPIDFCoefficients(P * k, I * k, D * k, F * k);
                lastTuneP = P;
                lastTuneI = I;
                lastTuneD = D;
                lastTuneF = F;
                lastK = k;
            }
            midtake.setVelocity(rpm);
        }else midtake.setVelocity(0);


    }

    public double getBatteryFactor(){ return bat.factor(); }

    public void Tune(double P, double I, double D, double F, double rpm){
        if (P != lastTuneP || I != lastTuneI || D != lastTuneD || F != lastTuneF) {
            midtake.setVelocityPIDFCoefficients(P, I, D, F);
            lastTuneP = P;
            lastTuneI = I;
            lastTuneD = D;
            lastTuneF = F;
            lastK = -1;   // Activate reaplica o PIDF compensado depois do Tune
        }
        midtake.setVelocity(rpm);
    }
    public void runWithout(boolean on, double potence){
        if (on){
            midtake.setPower(potence);
        }
        else midtake.setPower(0);

    }
    public void DualTune(double P, double I, double D, double F, double rpm, double potence, boolean Mode, boolean Ligar){

        if (Mode){
            if (P != lastTuneP || I != lastTuneI || D != lastTuneD || F != lastTuneF) {
                midtake.setVelocityPIDFCoefficients(P, I, D, F);
                lastTuneP = P;
                lastTuneI = I;
                lastTuneD = D;
                lastTuneF = F;
                lastK = -1;   // Activate reaplica o PIDF compensado depois do Tune
            }
            midtake.setVelocity(rpm);
        }
        else{

            midtake.setPower(!Ligar ? potence : 0);
        }


    }


    public double getVelocity(){ return midtake.getVelocity();}
    /** Corrente do motor (A): alta com velocidade baixa = travado ou brigando. */
    public double getCurrentAmps(){ return midtake.getCurrent(CurrentUnit.AMPS); }

    /** Saída do motor para telemetria e ferramentas antigas. */
    public double getAssistPower(){ return midtake.getPower(); }

    /** Segue o alvo do shooter em ticks/s. */
    public void followShooter(boolean on, double shooterTarget){
        Activate(on, FOLLOW_P, FOLLOW_F, 0, FOLLOW_D, shooterTarget);
    }

}
