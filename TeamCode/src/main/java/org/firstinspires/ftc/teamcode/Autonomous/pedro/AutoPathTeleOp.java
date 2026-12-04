package org.firstinspires.ftc.teamcode.Autonomous.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;

/**
 * Leva robô da pose atual até um dos 8 locais fixos, no TeleOp.
 * Botão apertado -> menor rota pelos cantos sem cruzar o meio, heading travado no do clique.
 * Quem chama decide o override (stick). A rota é calculada em AutoRoute.
 */
public class AutoPathTeleOp {

    private final Follower follower;

    // 8 locais. null = sem coordenada ainda, botão ignorado
    private final Pose[] locais = {
            HiveTracking.StartPose.RED_PARK.toPose(),  // L1
            HiveTracking.StartPose.BLUE_PARK.toPose(), // L2
            HiveTracking.StartPose.RED_MIDDLE.toPose(), // L3
            HiveTracking.StartPose.BLUE_MIDDLE.toPose(), // L4
            null, // L5
            null, // L6
            null, // L7
            null  // L8
    };

    // estado anterior de cada botão (borda de subida)
    private final boolean[] antes = new boolean[8];

    public AutoPathTeleOp(Follower follower) {
        this.follower = follower;
    }

    public void GoToPosition(boolean b1, boolean b2, boolean b3, boolean b4,
                             boolean b5, boolean b6, boolean b7, boolean b8) {
        boolean[] agora = {b1, b2, b3, b4, b5, b6, b7, b8};
        for (int i = 0; i < 8; i++) {
            // só dispara no instante que aperta, não enquanto segura
            if (agora[i] && !antes[i] && locais[i] != null && !AutoRoute.chegou(follower.pose(), locais[i])) {
                follower.follow(AutoRoute.caminho(follower.pose(), locais[i]));
            }
            antes[i] = agora[i];
        }
    }

    public void HoldPosition(Follower follower, Pose currentPos, double Xtarget, double Ytarget, double X, double Y){

        // longe em QUALQUER eixo: volta por path (só cria um, não recria todo loop)
        if (Math.abs(Xtarget-X) > 3 || Math.abs(Ytarget-Y) > 3){
            if (!follower.following()) follower.follow(pathzika(currentPos, follower));
        }
        else {
            follower.hold(currentPos);
        }

    }

    private Path pathzika(Pose pose, Follower follower){
        // heading constante => o da pose travada; sem isso o Pedro lança "path has no heading"
        return line(follower.pose(), pose).constant(pose);
    }
}
