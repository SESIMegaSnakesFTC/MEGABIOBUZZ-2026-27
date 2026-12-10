package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {

    DcMotorEx shooter;
    VoltageSensor battery;
    ElapsedTime timer = new ElapsedTime();

    private final double p = 64;

    static final double BasePotence = 15.5;
    static final double PorcentOfBatteryOf = 13.25;
    static final double d = 5;

    double lastF = BasePotence;
    double cachedVolts;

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
        shooter.setVelocityPIDFCoefficients(p, 0, 0, BasePotence);

        // So busca o sensor se nenhum foi passado no construtor
        if (battery == null && hardwareMap.voltageSensor.iterator().hasNext()){
            battery = hardwareMap.voltageSensor.iterator().next();
        }
        cachedVolts = (battery != null) ? battery.getVoltage() : PorcentOfBatteryOf;
        bat = new BatteryComp(battery);
        bat.update();
        lastK = -1;
        timer.reset();
    }

    /** Compensacao de bateria (P, D e F escalados pela tensao). */
    private BatteryComp bat;
    private double lastK = -1;

    public void Activate(boolean RT_ON, double TargetVelocity){

        if (bat == null) bat = new BatteryComp(battery);
        bat.update();   // le a tensao sempre, inclusive desligado (bateria em repouso e a referencia mais limpa)

        if (RT_ON){
            // Bateria baixa -> fator > 1 -> PIDF mais forte: mesma resposta e mesma recuperacao entre bolas
            double k = bat.factor();
            if (Math.abs(k - lastK) > 0.01){
                shooter.setVelocityPIDFCoefficients(p * k, 0, d * k, BasePotence * k);
                lastK = k;
                lastF = BasePotence * k;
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
}
