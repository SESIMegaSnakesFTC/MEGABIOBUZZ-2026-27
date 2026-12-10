package org.firstinspires.ftc.teamcode.Mech.MainMech;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

// Fator NOMINAL_V / tensao filtrada: multiplica o PIDF do shooter e do midTake
public class BatteryComp {

    public static double NOMINAL_V = 13.25;
    public static double MIN_FACTOR = 0.97, MAX_FACTOR = 1.03;
    public static double ALPHA = 0.1;
    /** Aumenta a correção relativa sem elevar o fator na tensão nominal. */
    public static double COMPENSATION_GAIN = 0.25;

    private VoltageSensor sensor;
    private double volts = Double.NaN;
    private long lastReadNs = 0;

    public BatteryComp(VoltageSensor sensor) {
        this.sensor = sensor;
    }

    public void init(HardwareMap hardwareMap) {
        if (sensor == null && hardwareMap.voltageSensor.iterator().hasNext()) {
            sensor = hardwareMap.voltageSensor.iterator().next();
        }
    }

    // Le a cada 100 ms (leitura custa tempo de loop)
    public void update() {
        if (sensor == null) return;
        long now = System.nanoTime();
        if (lastReadNs != 0 && now - lastReadNs < 100_000_000L) return;
        lastReadNs = now;
        double v = sensor.getVoltage();
        if (v < 7.0) return;
        volts = Double.isNaN(volts) ? v : volts + ALPHA * (v - volts);
    }

    public double factor() {
        if (Double.isNaN(volts)) return 1.0;
        double ratio = NOMINAL_V / volts;
        double factor = 1.0 + COMPENSATION_GAIN * (ratio - 1.0);
        return Math.max(MIN_FACTOR, Math.min(MAX_FACTOR, factor));
    }

    public double getVolts() { return volts; }
}
