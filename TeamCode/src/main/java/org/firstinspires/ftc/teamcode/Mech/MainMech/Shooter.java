package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import com.qualcomm.robotcore.hardware.VoltageSensor;

public class Shooter {

    /** Ticks por volta do encoder interno do motor. */
    private static final double MOTOR_TICKS_PER_REV = 28.0;
    public static double kP = 64, kI = 0, kD = 5, kF = 15.5;
    public static double MAX_TICKS_PER_SEC = 2800;

    DcMotorEx shooter;
    VoltageSensor battery;
    private BatteryComp bat;
    private double lastK = -1;

    private double lastTuneP = -1, lastTuneI = -1, lastTuneD = -1, lastTuneF = -1;


    // Sem sensor: o init busca o sensor de tensao sozinho
    public Shooter(){
        this(null);
    }

    // Com sensor: usa o sensor passado pelo OpMode
    public Shooter(VoltageSensor battery){
        this.battery = battery;
    }

    public void init(HardwareMap hardwareMap){

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        // So busca o sensor se nenhum foi passado no construtor
        if (battery == null && hardwareMap.voltageSensor.iterator().hasNext()){
            battery = hardwareMap.voltageSensor.iterator().next();
        }
        bat = new BatteryComp(battery);
        bat.update();
        lastK = -1;
    }

    public void Activate(boolean RT_ON, double TargetVelocity){

        if (bat == null) bat = new BatteryComp(battery);
        bat.update();   // le a tensao sempre, inclusive desligado (bateria em repouso e a referencia mais limpa)

        if (RT_ON){
            // Bateria baixa -> fator > 1 -> PIDF mais forte: mesma resposta e mesma recuperacao entre bolas
            double k = bat.factor();
            if (Math.abs(k - lastK) > 0.01){
                shooter.setVelocityPIDFCoefficients(kP * k, kI * k, kD * k, kF * k);
                lastK = k;
            }

            shooter.setVelocity(TargetVelocity);
        }
        else{
            shooter.setVelocity(0);
        }

    }

    /** Fator de bateria aplicado agora (telemetria). */
    public double getBatteryFactor(){ return bat == null ? 1.0 : bat.factor(); }
    public double getBatteryVolts(){ return bat == null ? Double.NaN : bat.getVolts(); }

    public void Tune(double P, double I, double D, double F, double rpm){
        if (P != lastTuneP || I != lastTuneI || D != lastTuneD || F != lastTuneF) {
            shooter.setVelocityPIDFCoefficients(P, I, D, F);
            lastTuneP = P;
            lastTuneI = I;
            lastTuneD = D;
            lastTuneF = F;
            lastK = -1;   // Activate reaplica o PIDF compensado depois do Tune
        }
        shooter.setVelocity(rpm);
    }
    public void runWithoutCoef(boolean on){
        shooter.setPower(on ? 1 : 0);
    }

    public void DualTune(double P, double I, double D, double F, double rpm, double potence, boolean Mode, boolean Ligar){

        if (Mode){
            if (P != lastTuneP || I != lastTuneI || D != lastTuneD || F != lastTuneF) {
                shooter.setVelocityPIDFCoefficients(P, I, D, F);
                lastTuneP = P;
                lastTuneI = I;
                lastTuneD = D;
                lastTuneF = F;
                lastK = -1;   // Activate reaplica o PIDF compensado depois do Tune
            }
            shooter.setVelocity(rpm);
        }
        else{

            shooter.setPower(!Ligar ? potence : 0);
        }


    }


    public double getVelocity(){ return shooter.getVelocity();}
    /** Corrente do motor (A): alta com velocidade baixa = travado ou brigando. */
    public double getCurrentAmps(){ return shooter.getCurrent(CurrentUnit.AMPS); }

    public double getVelocityRpm(){ return ticksToRpm(getVelocity()); }
    public double getControlPower(){ return shooter.getPower(); }
    public double getRawVelocityTicks(){ return getVelocity(); }
    public static double ticksToRpm(double ticksPerSec){
        return ticksPerSec * 60.0 / MOTOR_TICKS_PER_REV;
    }

    public static double rpmToTicks(double rpm){
        return rpm * MOTOR_TICKS_PER_REV / 60.0;
    }

    public void setPIDF(double P, double I, double D, double F){
        boolean changed = kP != P || kI != I || kD != D || kF != F;
        kP = P;
        kI = I;
        kD = D;
        kF = F;
        if (changed) lastK = -1;
    }
}
