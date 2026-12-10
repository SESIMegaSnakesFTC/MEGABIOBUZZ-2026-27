package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

public class Shooter {

    /** TBE direto no eixo medido: 2048 ciclos quadratura x 4. */
    public static final double TBE_TICKS_PER_REV = 8192.0;
    private static final double P = 0.00020;
    private static final double F = 0.00065;
    private static final double MAX_RPM = 6000.0;
    private static final long SAMPLE_NS = 20_000_000L;

    DcMotorEx shooter;
    VoltageSensor battery;

    private BatteryComp bat;
    private double nativeTicksPerRev = TBE_TICKS_PER_REV;
    private int lastEncoderPosition;
    private long lastSampleNs;
    private double measuredTicksPerSecond;
    private double targetRpm;
    private double softwareP = P, softwareF = F;
    private double lastControlPower;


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
        nativeTicksPerRev = shooter.getMotorType().getTicksPerRev();
        if (nativeTicksPerRev <= 0) nativeTicksPerRev = TBE_TICKS_PER_REV;
        MotorConfigurationType encoderType = shooter.getMotorType().clone();
        encoderType.setTicksPerRev(TBE_TICKS_PER_REV);
        shooter.setMotorType(encoderType);
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lastEncoderPosition = shooter.getCurrentPosition();
        lastSampleNs = System.nanoTime();

        // So busca o sensor se nenhum foi passado no construtor
        if (battery == null && hardwareMap.voltageSensor.iterator().hasNext()){
            battery = hardwareMap.voltageSensor.iterator().next();
        }
        bat = new BatteryComp(battery);
        bat.update();
    }

    public void Activate(boolean RT_ON, double TargetVelocity){

        if (bat == null) bat = new BatteryComp(battery);
        bat.update();

        updateEncoderSpeed();
        targetRpm = RT_ON ? Math.max(0, Math.min(MAX_RPM, TargetVelocity)) : 0;
        lastControlPower = controlPower(targetRpm, bat.factor());
        shooter.setPower(lastControlPower);

    }

    public double getBatteryFactor(){ return bat == null ? 1.0 : bat.factor(); }
    public double getBatteryVolts(){ return bat == null ? Double.NaN : bat.getVolts(); }

    public void Tune(double P, double I, double D, double F, double rpm){
        softwareP = this.P * Math.max(0, P) / 64.0;
        softwareF = this.F * Math.max(0, F) / 15.5;
        updateEncoderSpeed();
        targetRpm = Math.max(0, Math.min(MAX_RPM, rpm));
        if (bat == null) bat = new BatteryComp(battery);
        bat.update();
        lastControlPower = controlPower(targetRpm, bat.factor());
        shooter.setPower(lastControlPower);
    }
    public void runWithoutCoef(boolean on){
        lastControlPower = on ? 1 : 0;
        shooter.setPower(lastControlPower);
    }

    public void runAtPower(double power){
        lastControlPower = Math.max(-1, Math.min(1, power));
        shooter.setPower(lastControlPower);
    }

    public void DualTune(double P, double I, double D, double F, double rpm, double potence, boolean Mode, boolean Ligar){

        if (Mode){
            Tune(P, I, D, F, rpm);
        }
        else{
            lastControlPower = !Ligar ? potence : 0;
            shooter.setPower(lastControlPower);
        }


    }


    /** Mantém compatibilidade: velocidade medida em RPM pelo Through Bore. */
    public double getVelocity(){
        updateEncoderSpeed();
        return measuredTicksPerSecond * 60.0 / TBE_TICKS_PER_REV;
    }

    /** RPM real medido pelo Through Bore, assumindo acoplamento direto ao eixo. */
    public double getVelocityRpm(){
        updateEncoderSpeed();
        return measuredTicksPerSecond * 60.0 / TBE_TICKS_PER_REV;
    }
    public double getNativeTicksPerRev(){ return nativeTicksPerRev; }
    public double getControlPower(){ return lastControlPower; }

    public void TuneRpm(double P, double I, double D, double F, double rpm){
        softwareP = this.P * Math.max(0, P) / 64.0;
        softwareF = this.F * Math.max(0, F) / 15.5;
        updateEncoderSpeed();
        targetRpm = Math.max(0, Math.min(MAX_RPM, rpm));
        if (bat == null) bat = new BatteryComp(battery);
        bat.update();
        lastControlPower = controlPower(targetRpm, bat.factor());
        shooter.setPower(lastControlPower);
    }

    private void updateEncoderSpeed() {
        long now = System.nanoTime();
        long elapsed = now - lastSampleNs;
        if (elapsed < SAMPLE_NS) return;
        int position = shooter.getCurrentPosition();
        measuredTicksPerSecond = (position - lastEncoderPosition) * 1_000_000_000.0 / elapsed;
        lastEncoderPosition = position;
        lastSampleNs = now;
    }

    private double controlPower(double target, double batteryFactor) {
        if (target <= 0) return 0;
        double measuredRpm = Math.abs(measuredTicksPerSecond) * 60.0 / TBE_TICKS_PER_REV;
        double feedForward = softwareF * target * batteryFactor;
        double correction = softwareP * (target - measuredRpm);
        return Math.max(0, Math.min(1, feedForward + correction));
    }

    public void girar(boolean GIRAR){
        lastControlPower = GIRAR ? 1 : 0;
        shooter.setPower(lastControlPower);
    }
}
