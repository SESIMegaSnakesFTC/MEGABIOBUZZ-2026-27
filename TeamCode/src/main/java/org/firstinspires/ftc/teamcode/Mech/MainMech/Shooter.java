package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Shooter com PIDF no codigo, igual ao setVelocityPIDFCoefficients do hub.
 *
 * Por que nao usar o PIDF do hub: o Through Bore (8192 ticks/volta) esta na porta do shooter,
 * e o hub so aceita velocidade ate 32767 ticks/s (~240 RPM nesse encoder).
 *
 * Solucao: le o TBE, converte para ticks/s do MOTOR (28 ticks/volta, sem reducao) e roda
 * o mesmo PIDF do hub aqui. Unidades iguais as do setVelocity antigo:
 * alvo em ticks/s do motor (tabela 1270..1470) e ganhos na escala do hub (P 64, F 15.5...).
 */
public class Shooter {

    /** TBE direto no eixo: 2048 ciclos x 4. */
    public static final double TBE_TICKS_PER_REV = 8192.0;
    /** Encoder do motor sem reducao (goBILDA / REV HD Hex bare = 28). */
    public static double MOTOR_TICKS_PER_REV = 28.0;
    /** Escala do PIDF do hub: potencia = soma / 32767 (F = 32767 / velocidade maxima). */
    private static final double HUB_SCALE = 32767.0;

    // >>> GANHOS (mesma escala do setVelocityPIDFCoefficients). Ajustar no OpMode "Tuning Shooter PIDF". <<<
    public static double kP = 40;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 15.5;

    public static double MAX_TICKS_PER_SEC = 2800;   // 6000 RPM x 28 / 60
    public static double VEL_ALPHA = 0.35;           // filtro da velocidade medida (1 = sem filtro)
    public static double I_MAX_POWER = 0.25;         // limite da parte I (em potencia)
    private static final long SAMPLE_NS = 25_000_000L; // janela minima de medicao

    DcMotorEx shooter;
    VoltageSensor battery;

    private BatteryComp bat;
    private int lastEncoderPosition;
    private long lastSampleNs;
    private double velTicks = 0;          // velocidade filtrada, ticks/s do motor
    private double rawVelTicks = 0;       // sem filtro
    private double lastVelForD = 0;
    private double integral = 0;
    private long lastControlNs = 0;
    private double targetTicks = 0;
    private double lastControlPower;
    private boolean newSample = false;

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

    /** Liga no alvo em ticks/s do motor (mesma unidade do setVelocity antigo e da tabela). */
    public void Activate(boolean on, double targetTicksPerSec){
        run(on ? targetTicksPerSec : 0);
    }

    /** Troca os ganhos (escala do hub). */
    public void setPIDF(double p, double i, double d, double f){
        kP = Math.max(0, p);
        kI = Math.max(0, i);
        kD = Math.max(0, d);
        kF = Math.max(0, f);
    }

    /** Compatibilidade: ganhos + alvo em ticks/s do motor. */
    public void Tune(double P, double I, double D, double F, double targetTicksPerSec){
        setPIDF(P, I, D, F);
        run(targetTicksPerSec);
    }

    public void TuneRpm(double P, double I, double D, double F, double targetTicksPerSec){
        Tune(P, I, D, F, targetTicksPerSec);
    }

    public void DualTune(double P, double I, double D, double F, double targetTicksPerSec,
                         double potence, boolean Mode, boolean Ligar){
        if (Mode) Tune(P, I, D, F, targetTicksPerSec);
        else runAtPower(!Ligar ? potence : 0);
    }

    public void runWithoutCoef(boolean on){ runAtPower(on ? 1 : 0); }

    public void girar(boolean GIRAR){ runAtPower(GIRAR ? 1 : 0); }

    public void runAtPower(double power){
        updateEncoderSpeed();
        targetTicks = 0;
        integral = 0;
        lastControlPower = Math.max(-1, Math.min(1, power));
        shooter.setPower(lastControlPower);
    }

    // ---------------- leitura ----------------

    /** Velocidade filtrada em ticks/s do motor (mesma unidade do alvo). */
    public double getVelocity(){
        updateEncoderSpeed();
        return velTicks;
    }

    public double getVelocityTicks(){ return getVelocity(); }

    /** RPM do eixo (TBE), filtrado. */
    public double getVelocityRpm(){ return ticksToRpm(getVelocity()); }

    /** Velocidade sem filtro, ticks/s do motor (para ver o ruido). */
    public double getRawVelocityTicks(){ return rawVelTicks; }

    public double getTargetTicks(){ return targetTicks; }
    public double getControlPower(){ return lastControlPower; }
    public double getBatteryFactor(){ return bat == null ? 1.0 : bat.factor(); }
    public double getBatteryVolts(){ return bat == null ? Double.NaN : bat.getVolts(); }

    public static double ticksToRpm(double ticksPerSec){ return ticksPerSec * 60.0 / MOTOR_TICKS_PER_REV; }
    public static double rpmToTicks(double rpm){ return rpm * MOTOR_TICKS_PER_REV / 60.0; }

    // ---------------- controle ----------------

    private void run(double target){
        if (bat == null) bat = new BatteryComp(battery);
        bat.update();
        updateEncoderSpeed();

        targetTicks = Math.max(0, Math.min(MAX_TICKS_PER_SEC, target));
        lastControlPower = controlPower(targetTicks, bat.factor());
        shooter.setPower(lastControlPower);
    }

    private double controlPower(double target, double batteryFactor){
        long now = System.nanoTime();
        double dt = lastControlNs == 0 ? 0 : Math.min((now - lastControlNs) / 1e9, 0.1);
        lastControlNs = now;

        if (target <= 0){
            integral = 0;
            lastVelForD = velTicks;
            return 0;
        }

        double error = target - velTicks;

        // I: limitado para nao acumular demais na subida
        if (kI > 0 && dt > 0){
            integral += error * dt;
            double iMax = I_MAX_POWER * HUB_SCALE / kI;
            integral = Math.max(-iMax, Math.min(iMax, integral));
        } else {
            integral = 0;
        }

        // D na medida (nao no erro): mudar o alvo nao da tranco. So recalcula com amostra nova
        double deriv = 0;
        if (newSample && dt > 0){
            deriv = -(velTicks - lastVelForD) / dt;
            lastVelForD = velTicks;
            newSample = false;
        }

        double out = kF * target * batteryFactor
                + kP * error
                + kI * integral
                + kD * deriv;
        return Math.max(0, Math.min(1, out / HUB_SCALE));
    }

    private void updateEncoderSpeed(){
        long elapsed = System.nanoTime() - lastSampleNs;
        if (elapsed < SAMPLE_NS) return;

        // Bulk cache AUTO: ler 2x forca uma leitura nova agora, entao o tempo bate com a posicao
        shooter.getCurrentPosition();
        int position = shooter.getCurrentPosition();
        long now = System.nanoTime();
        elapsed = now - lastSampleNs;

        double tbeTicksPerSec = (position - lastEncoderPosition) * 1e9 / elapsed;
        lastEncoderPosition = position;
        lastSampleNs = now;

        rawVelTicks = Math.abs(tbeTicksPerSec) * MOTOR_TICKS_PER_REV / TBE_TICKS_PER_REV;
        velTicks += VEL_ALPHA * (rawVelTicks - velTicks);
        newSample = true;
    }
}
