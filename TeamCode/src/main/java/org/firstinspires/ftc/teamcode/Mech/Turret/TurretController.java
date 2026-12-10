package org.firstinspires.ftc.teamcode.Mech.Turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;



public class TurretController {
    private final DcMotorEx motor;
    private double target = 0;
    private double lastPower = 0;
    private double offsetDeg = 0;   // soma no encoder: turret nao comeca em 0

    public boolean enabled = false;   //para Controle manual
    public double manualPower = 0;
    public double angleDeg = 0;
    public double velDegPerSec = 0;   //Velocidade com filtro
    /** Instante (ms) em que angleDeg foi lido do encoder. 0 = ainda nao leu. */
    public long angleTimeMs = 0;

    public TurretController(DcMotorEx motor) {
        this.motor = motor;
        motor.setDirection(TurretConfig.turretReversed
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }


    public void setTarget(double deg) {
        // Normal: equivalente (+-360) mais perto de onde a turret ESTA.
        // Dando a volta pelo outro lado: mais perto do alvo escolhido no destravamento,
        // senao no proximo loop ela escolheria de novo o caminho travado.
        double ref = unwinding ? target : angleDeg;
        double best = Double.NaN;
        for (int k = -3; k <= 3; k++) {
            double c = deg + 360.0 * k;
            if (c < TurretConfig.minDeg || c > TurretConfig.maxDeg) continue;
            if (Double.isNaN(best) || Math.abs(c - ref) < Math.abs(best - ref)) best = c;
        }
        target = Double.isNaN(best) ? clamp(deg, TurretConfig.minDeg, TurretConfig.maxDeg) : best;
    }

    // ---------- Destravamento: travou no giro -> vai pelo outro lado ----------
    /** Erro minimo (graus) para considerar que ela devia estar andando. */
    public static double STALL_MIN_ERR_DEG = 15;
    /** Abaixo disso (graus/s) com forca alta = parada. */
    public static double STALL_MAX_VEL = 8;
    /** Potencia minima aplicada para contar como "forcando". */
    public static double STALL_MIN_POWER = 0.25;
    /** Tempo forcando sem andar ate desistir do caminho (ms). */
    public static double STALL_TIME_MS = 350;

    private boolean unwinding = false;
    private double stallMs = 0;
    private long lastUpdNs = 0;
    private int voltas = 0;

    /** true enquanto esta dando a volta pelo outro lado. */
    public boolean isUnwinding() { return unwinding; }
    /** Quantas vezes destravou (telemetria). */
    public int getVoltas() { return voltas; }

    private void checkStall(double err, double power) {
        long ns = System.nanoTime();
        double dtMs = lastUpdNs == 0 ? 0 : Math.min((ns - lastUpdNs) / 1e6, 100);
        lastUpdNs = ns;

        if (unwinding && Math.abs(err) < STALL_MIN_ERR_DEG) unwinding = false;   // chegou

        boolean forcando = Math.abs(err) > STALL_MIN_ERR_DEG && Math.abs(power) >= STALL_MIN_POWER
                && Math.abs(velDegPerSec) < STALL_MAX_VEL;
        stallMs = forcando ? stallMs + dtMs : 0;
        if (stallMs < STALL_TIME_MS) return;
        stallMs = 0;

        // O mesmo angulo pelo OUTRO lado (+-360), se couber nos limites
        double alt = target + (target > angleDeg ? -360.0 : 360.0);
        if (alt >= TurretConfig.minDeg && alt <= TurretConfig.maxDeg) {
            target = alt;
            unwinding = true;
            voltas++;
        }
    }

    /** Alvo exato, sem trocar pelo equivalente +-360 mais perto (ex.: guardar em -180, nao +180). */
    public void setTargetExact(double deg) {
        target = clamp(deg, TurretConfig.minDeg, TurretConfig.maxDeg);
    }

    // Define o angulo atual (ex.: angulo final do autonomo); o encoder foi zerado no construtor
    public void setAngle(double deg) {
        offsetDeg = deg - motor.getCurrentPosition() / TurretConfig.ticksPerDeg();
        angleDeg = deg;
        target = deg;
    }

    public double getTarget() { return target; }
    public double getError() { return target - angleDeg; }
    public boolean atTarget(double tolDeg) { return Math.abs(getError()) < tolDeg; }
    public double getLastPower() { return lastPower; }



    /** @param targetVelDegPerSec velocidade que o ALVO esta andando (relativa ao chassi), em graus/s */
    public void update(double targetVelDegPerSec, double battV) {
        // >>>Leituras<<<

        double tpd = TurretConfig.ticksPerDeg();
        angleDeg = motor.getCurrentPosition() / tpd + offsetDeg;
        angleTimeMs = System.currentTimeMillis();
        double rawVel = motor.getVelocity() / tpd;
        velDegPerSec = 0.7 * velDegPerSec + 0.3 * rawVel; // passa-baixa; pesos somam 1 (senao a vel. sai menor que a real)

        if (!enabled) {
            unwinding = false;
            stallMs = 0;
            double mp = manualPower;
            if ((angleDeg >= TurretConfig.maxDeg && mp > 0) ||
                    (angleDeg <= TurretConfig.minDeg && mp < 0)) mp = 0;  // não passa dos 400
            write(mp);
            return;
        }


        double err = getError();
        double p = (Math.abs(err) < TurretConfig.deadbandDeg)
                ? 0.0
                : TurretConfig.kP * err + TurretConfig.kS * Math.signum(err);


        // kV empurra na velocidade do alvo; kD amortece so a DIFERENCA de velocidade
        // (antes o D freava a turret justamente quando ela precisava acompanhar o giro do chassi)
        double velErr = targetVelDegPerSec - velDegPerSec;
        double power = p + TurretConfig.kV * targetVelDegPerSec + TurretConfig.kD * velErr;

        // compensação de bateria
        if (battV > 1.0) power *= TurretConfig.nominalV / battV;
        power = clamp(power, -TurretConfig.maxPower, TurretConfig.maxPower);
        if ((angleDeg >= TurretConfig.maxDeg && power > 0) ||
                (angleDeg <= TurretConfig.minDeg && power < 0)) power = 0;

        // parada no limite tambem conta: forca 0 la, mas o alvo continua do outro lado
        checkStall(err, (Math.abs(err) > STALL_MIN_ERR_DEG && power == 0) ? STALL_MIN_POWER : power);
        write(power);
    }


    private void write(double p) {
        if (p == 0 || Math.abs(p - lastPower) > 0.005) {
            motor.setPower(p);
            lastPower = p;
        }
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}