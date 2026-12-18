package org.firstinspires.ftc.teamcode.Mech;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretController;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.VisionPoseCorrector;

/**
 * Colunas comuns do log, iguais no TeleOp e nos autônomos (o replay abre os dois).
 * Chame antes de log.commit(). Colunas extras de cada OpMode entram depois.
 */
public final class LogRow {

    private LogRow() {}

    /**
     * @param odo       pose do Pinpoint ANTES da correção da Limelight
     * @param x,y,headDeg pose DEPOIS da correção (polegadas e graus)
     * @param shAlvo    alvo do shooter em ticks/s
     * @param hood      posição do hood (0-1)
     */
    public static void put(MatchLogger log, Pose odo, double x, double y, double headDeg,
                           VisionPoseCorrector vision, TurretController turret, TurretTracking tracker,
                           boolean trackingOn, Shooter shooter, double shAlvo, double distHive,
                           double hood, double bateria, boolean shooterOn, boolean gateOpen, boolean red) {
        log.put("odo_x", odo.x());
        log.put("odo_y", odo.y());
        log.put("odo_h", Math.toDegrees(odo.heading()));
        log.put("pose_x", x);
        log.put("pose_y", y);
        log.put("pose_h", headDeg);
        log.put("vis_status", vision.getStatus());
        log.put("vis_x", vision.getVisionX());
        log.put("vis_y", vision.getVisionY());
        log.put("turret_deg", turret.angleDeg);
        log.put("turret_alvo", turret.getTarget());
        log.put("track_estado", trackingOn ? tracker.state : "OFF");
        log.put("ll_tx", tracker.getLastTx());
        log.put("ll_tag", tracker.getLastTagId());
        log.put("sh_alvo", shAlvo);                      // ticks/s
        log.put("sh_vel", shooter.getVelocity());        // ticks/s
        log.put("sh_pot", shooter.getControlPower());
        log.put("dist_hive", distHive);
        log.put("hood", hood);
        log.put("bateria", bateria);
        log.put("rt_on", shooterOn);
        log.put("gate", gateOpen);
        log.put("vermelho", red);
    }
}
