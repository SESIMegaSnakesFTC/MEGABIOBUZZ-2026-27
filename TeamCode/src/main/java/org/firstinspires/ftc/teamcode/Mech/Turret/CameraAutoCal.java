package org.firstinspires.ftc.teamcode.Mech.Turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.Arrays;

/**
 * Auto-calibracao da INCLINACAO da Limelight, com o robo em uso.
 *
 * Com o robo parado vendo tags, sabemos (pela pose) onde a camera esta e onde cada tag esta,
 * inclusive a ALTURA da tag (do .fmap). Entao sabemos o angulo real ate a tag. A camera mede
 * o ty. A diferenca e exatamente a inclinacao da camera:
 *
 *     inclinacao = atan2( sin(elev), cos(elev) * cos(azim) ) - ty
 *
 * (conta exata para camera inclinada, vale mesmo com a tag fora do centro da imagem).
 * Cada frame bom vira uma amostra; usamos a MEDIANA (ignora frames ruins). Quando ha amostras
 * suficientes e elas concordam entre si, o valor vai para TurretConfig.camPitchDeg sozinho.
 */
public class CameraAutoCal {

    public static int MIN_SAMPLES = 40;          // amostras para confiar
    public static double MAX_SPREAD_DEG = 2.5;   // amostras tem que concordar (faixa entre quartis)
    public static double MAX_TURN_DEG_S = 15;    // so mede com o chassi parado...
    public static double MAX_TURRET_DEG_S = 15;  // ...a turret parada...
    public static double MAX_SPEED_IN_S = 4;     // ...e o robo sem andar
    private static final int CAP = 300;

    private final double[] buf = new double[CAP];
    private int count = 0, idx = 0;
    private double lastTs = -1;
    private double estimate = Double.NaN, spread = Double.NaN;
    private double lastX = Double.NaN, lastY = Double.NaN;
    private long lastMs = 0;
    private double speed = 0;
    private int sinceSort = 0;

    private double lastH = Double.NaN, turn = 0;

    public void update(LLResult r, HiveTracking hive, double x, double y, double headingDeg,
                       double turretDeg, double turretVelDegS) {
        long now = System.currentTimeMillis();
        if (!Double.isNaN(lastX) && now > lastMs) {
            double dt = (now - lastMs) / 1000.0;
            speed += 0.3 * (Math.hypot(x - lastX, y - lastY) / dt - speed);
            double dh = headingDeg - lastH;
            dh = ((dh + 180) % 360 + 360) % 360 - 180;
            turn += 0.3 * (Math.abs(dh) / dt - turn);
        }
        lastX = x; lastY = y; lastH = headingDeg; lastMs = now;
        double chassisTurnDegS = turn;

        if (r == null || !r.isValid() || r.getStaleness() > TurretConfig.maxStaleMs) return;
        if (r.getTimestamp() == lastTs) return;
        lastTs = r.getTimestamp();
        if (speed > MAX_SPEED_IN_S || Math.abs(chassisTurnDegS) > MAX_TURN_DEG_S
                || Math.abs(turretVelDegS) > MAX_TURRET_DEG_S) return;

        double[] cam = cameraPosition(x, y, headingDeg, turretDeg);
        double camDir = headingDeg + turretDeg;

        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (!hive.isTrackedTag(id)) continue;
            double[] p = HiveTracking.getTagPosition(id);
            double tz = HiveTracking.getTagHeightIn(id);
            if (p == null || Double.isNaN(tz)) continue;

            double horiz = Math.hypot(p[0] - cam[0], p[1] - cam[1]);
            if (horiz < 6) continue;
            double elev = Math.atan2(tz - TurretConfig.camHeightIn, horiz);
            double azim = Math.toRadians(Math.toDegrees(Math.atan2(p[1] - cam[1], p[0] - cam[0])) - camDir);
            double ty = TurretConfig.txNoCrosshair ? f.getTargetYDegreesNoCrosshair() : f.getTargetYDegrees();

            double pitch = Math.toDegrees(Math.atan2(Math.sin(elev), Math.cos(elev) * Math.cos(azim))) - ty;
            if (pitch < -10 || pitch > 80) continue;   // absurdo: tag errada / pose errada

            buf[idx] = pitch;
            idx = (idx + 1) % CAP;
            if (count < CAP) count++;
            sinceSort++;
        }

        if (sinceSort >= 5 && count >= 5) {
            sinceSort = 0;
            double[] s = Arrays.copyOf(buf, count);
            Arrays.sort(s);
            estimate = s[count / 2];
            spread = s[(3 * count) / 4] - s[count / 4];

            if (TurretConfig.autoPitch && count >= MIN_SAMPLES && spread <= MAX_SPREAD_DEG) {
                TurretConfig.camPitchDeg = estimate;
                TurretConfig.pitchCalibrated = true;
            }
        }
    }

    /** Posicao (x, y) da LENTE no campo. */
    public static double[] cameraPosition(double x, double y, double headingDeg, double turretDeg) {
        double[] axis = HiveTracking.turretAxis(x, y, headingDeg);
        double cam = Math.toRadians(headingDeg + turretDeg);
        double fwd = TurretConfig.PoseCorrection.camFwdIn;
        double left = TurretConfig.PoseCorrection.camLeftIn;
        return new double[]{
                axis[0] + fwd * Math.cos(cam) - left * Math.sin(cam),
                axis[1] + fwd * Math.sin(cam) + left * Math.cos(cam)
        };
    }

    public void reset() { count = 0; idx = 0; estimate = Double.NaN; spread = Double.NaN; }
    public double getEstimate() { return estimate; }
    public double getSpread() { return spread; }
    public int getCount() { return count; }
}
