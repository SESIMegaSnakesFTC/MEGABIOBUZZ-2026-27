package org.firstinspires.ftc.teamcode.Autonomous.pedro;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;

/**
 * Autônomo: Command que leva o robô até um local do HiveTracking.
 * Rota calculada em AutoRoute, na hora que o comando começa (pose real do robô).
 */
public class AutoPathAuto {

    private boolean FinishPath;
    private final Follower follower;

    public AutoPathAuto(Follower follower) {
        this.follower = follower;
    }

    /** Como o heading muda no trajeto (o heading final vem do StartPose do destino). */
    public enum Heading {
        FIXO,             // mantém o heading de onde saiu
        GIRA_NO_TRAJETO,  // gira devagar durante a rota inteira
        GIRA_CEDO         // termina de girar em 30% da rota, anda o resto já alinhado
    }

    /** Heading FIXO. */
    public Command goTo(HiveTracking.StartPose destino, double timeoutSeg) {
        return goTo(destino, timeoutSeg, Heading.FIXO);
    }

    /** Vai até o local; desiste após timeoutSeg (robô preso) e segue a sequência. */
    public Command goTo(HiveTracking.StartPose destino, double timeoutSeg, Heading modo) {
        return sequential(
                race(
                        lazy(() -> {
                            Pose atual = follower.pose();
                            if (AutoRoute.chegou(atual, destino.toPose())) return instant(() -> {});

                            Pose fim = destino.toPose();
                            return follow(follower, AutoRoute.caminho(atual, fim, pa -> {
                                switch (modo) {
                                    case GIRA_NO_TRAJETO: return pa.linear(atual, fim);
                                    case GIRA_CEDO:       return pa.linear(atual, fim, 0.3);
                                    default:              return pa.constant(atual);
                                }
                            }));
                        }),
                        waitMs(timeoutSeg * 1000)
                ),
                // para no timeout (race não para o follower); na chegada só segura onde está
                instant(() -> {follower.hold(follower.pose());
                        FinishPath = AutoRoute.chegou(follower.pose(), destino.toPose()); }));
    }

    public boolean HasArrived(){ return FinishPath;}
}
