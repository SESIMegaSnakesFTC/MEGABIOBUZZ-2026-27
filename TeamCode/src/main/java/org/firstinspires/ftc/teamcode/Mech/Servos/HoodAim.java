package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretConfig;
import org.firstinspires.ftc.teamcode.Mech.ValuesToShoot;

// Distancia ate a hive (tag 3D da Limelight; sem tag, pods) -> hood (0..1) e velocidade do shooter
public class HoodAim {

    // hood: perto (nearDistIn) -> hoodPosPerto, longe (farDistIn) -> hoodPosLonge, linear entre eles
    public static double nearDistIn = 40, farDistIn = 130;
    public static double hoodPosPerto = 0.07, hoodPosLonge = 0.87;

    public static double distAlpha = 0.12;        // filtro da distancia dos pods
    public static double frameAlpha = 0.35;       // filtro por frame novo da camera
    public static double maxJumpIn = 15;          // pulo maior que isso precisa de 2 frames seguidos
    public static double mouthOffsetIn = 3.5;     // boca da hive fica a frente do painel das tags
    public static double maxShooterAccel = 500;   // rampa do shooter (ticks/s por s)

    private double distFiltered = Double.NaN;
    private double shooterVel = Double.NaN;
    private String fonte = "-";
    private long lastNs = 0;
    private double lastTs = -1;
    private long lastSeenMs = 0;
    private int jumpFrames = 0;

    // Chamar todo loop. Cada frame novo da Limelight e usado uma vez so
    public void update(LLResult r, HiveTracking hive, double odoDistIn) {
        long ns = System.nanoTime();
        double dt = lastNs == 0 ? 0 : Math.min((ns - lastNs) / 1e9, 0.1);
        lastNs = ns;
        long now = System.currentTimeMillis();

        if (r != null && r.isValid() && r.getStaleness() < TurretConfig.maxStaleMs
                && r.getTimestamp() != lastTs) {
            lastTs = r.getTimestamp();
            double d = limelight3DDistanceIn(r, hive);
            if (!Double.isNaN(d)) {
                boolean pulo = !Double.isNaN(distFiltered) && Math.abs(d - distFiltered) > maxJumpIn;
                jumpFrames = pulo ? jumpFrames + 1 : 0;
                if (!pulo || jumpFrames >= 2) {
                    distFiltered = Double.isNaN(distFiltered) || pulo
                            ? d : distFiltered + frameAlpha * (d - distFiltered);
                    jumpFrames = 0;
                    lastSeenMs = now;
                    fonte = "LL-3D";
                }
            }
        }
        if (now - lastSeenMs >= 300) {
            if (!Double.isNaN(odoDistIn)) {
                distFiltered = Double.isNaN(distFiltered) ? odoDistIn
                        : distFiltered + distAlpha * (odoDistIn - distFiltered);
                fonte = "PODS";
            } else {
                fonte = Double.isNaN(distFiltered) ? "SEM TAG" : "SEGURANDO";
            }
        }

        double velAlvo = Double.isNaN(distFiltered) ? Double.NaN : ValuesToShoot.motorPower(distFiltered, hive.getAlliance());
        if (!Double.isNaN(velAlvo)) {
            if (Double.isNaN(shooterVel)) shooterVel = velAlvo;
            double step = maxShooterAccel * dt;
            shooterVel += Math.max(-step, Math.min(step, velAlvo - shooterVel));
        }
    }

    // Eixo da turret ate a boca da hive pela pose 3D de cada tag (camerapose_targetspace), mediana
    public static double limelight3DDistanceIn(LLResult r, HiveTracking hive) {
        double[] ds = new double[8];
        int n = 0;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (!hive.isTrackedTag(f.getFiducialId()) || n >= ds.length) continue;
            Pose3D p = f.getCameraPoseTargetSpace();
            if (p == null) continue;
            Position pos = p.getPosition().toUnit(DistanceUnit.INCH);
            if (pos.x == 0 && pos.y == 0 && pos.z == 0) continue;   // pipeline sem full 3D
            double h = Math.hypot(pos.x, pos.z);
            if (h < 6 || h > 200) continue;
            ds[n++] = h;
        }
        if (n == 0) return Double.NaN;
        java.util.Arrays.sort(ds, 0, n);
        double dCam = (n % 2 == 1) ? ds[n / 2] : 0.5 * (ds[n / 2 - 1] + ds[n / 2]);
        return dCam + TurretConfig.PoseCorrection.camFwdIn - mouthOffsetIn;
    }

    public double getHoodFraction() {
        if (Double.isNaN(distFiltered)) return Double.NaN;
        double t = (distFiltered - nearDistIn) / (farDistIn - nearDistIn);
        t = Math.max(0, Math.min(1, t));
        return hoodPosPerto + t * (hoodPosLonge - hoodPosPerto);
    }

    public double getShooterVel() { return shooterVel; }
    public double getDistance() { return distFiltered; }
    public String getFonte() { return fonte; }
}
