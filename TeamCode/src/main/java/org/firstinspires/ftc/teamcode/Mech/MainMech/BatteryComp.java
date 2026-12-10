package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Compensacao de bateria para os motores com controle de velocidade (shooter e midTake).
 *
 * A forca do motor e proporcional a (potencia x tensao). Com a bateria mais baixa, a mesma
 * potencia gira menos: o PIDF foi ajustado com a bateria em NOMINAL_V, entao multiplicamos
 * P, D e F por (NOMINAL_V / tensao atual). Assim o motor responde igual com bateria cheia
 * ou fraca, e recupera a velocidade entre uma bola e outra do mesmo jeito.
 */
public class BatteryComp {

    /** Tensao em que o PIDF do shooter/midTake foi ajustado (Shooter.PorcentOfBatteryOf). */
    public static double NOMINAL_V = 13.25;
    /** Limites do fator: protege de leitura ruim (fator alto demais = oscila). */
    public static double MIN_FACTOR = 0.85, MAX_FACTOR = 1.35;
    /** Filtro da tensao (0..1): a tensao CAI no instante do tiro; sem filtro o PIDF pularia junto. */
    public static double ALPHA = 0.1;

    private VoltageSensor sensor;
    private double volts = Double.NaN;

    public BatteryComp(VoltageSensor sensor) {
        this.sensor = sensor;
    }

    /** Se nenhum sensor foi passado, pega o primeiro do hardwareMap. */
    public void init(HardwareMap hardwareMap) {
        if (sensor == null && hardwareMap.voltageSensor.iterator().hasNext()) {
            sensor = hardwareMap.voltageSensor.iterator().next();
        }
    }

    private long lastReadNs = 0;

    /** Chamar todo loop. Le a tensao a cada 100 ms (a leitura custa tempo de loop) e filtra. */
    public void update() {
        if (sensor == null) return;
        long now = System.nanoTime();
        if (lastReadNs != 0 && now - lastReadNs < 100_000_000L) return;
        lastReadNs = now;
        double v = sensor.getVoltage();
        if (v < 7.0) return;   // leitura invalida
        volts = Double.isNaN(volts) ? v : volts + ALPHA * (v - volts);
    }

    /** Fator que multiplica o PIDF: > 1 com bateria baixa, < 1 com bateria acima da nominal. */
    public double factor() {
        if (Double.isNaN(volts)) return 1.0;
        double k = NOMINAL_V / volts;
        return Math.max(MIN_FACTOR, Math.min(MAX_FACTOR, k));
    }

    public double getVolts() { return volts; }
}
