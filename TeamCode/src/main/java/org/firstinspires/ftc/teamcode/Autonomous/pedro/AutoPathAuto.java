package org.firstinspires.ftc.teamcode.Autonomous.pedro;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;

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

    /** Formato da rota. */
    public enum Rota {
        CURVA, // pelos cantos com curva, sem cruzar o meio (padrão)
        RETA   // linha direta até o destino: NÃO desvia do meio, cuidado com a hive
    }

    /** Muda a velocidade dos proximos paths (fracao 0-1 da velocidade maxima). Vale ate mudar de novo; por antes do goTo. */
    public Command velocidade(double fracao) {
        return instant(() -> Constants.foresightConfigAuto.maxPathSpeed.set(fracao));
    }

    /** Heading FIXO. */
    public Command goTo(HiveTracking.StartPose destino, double timeoutSeg) {
        return goTo(destino, timeoutSeg, Heading.FIXO);
    }

    /** Rota CURVA. */
    public Command goTo(HiveTracking.StartPose destino, double timeoutSeg, Heading modo) {
        return goTo(destino, timeoutSeg, modo, Rota.CURVA);
    }

    /** Vai até o local; desiste após timeoutSeg (robô preso) e segue a sequência. */
    public Command goTo(HiveTracking.StartPose destino, double timeoutSeg, Heading modo, Rota rota) {
        return sequential(
                race(
                        lazy(() -> {
                            Pose atual = follower.pose();
                            if (AutoRoute.chegou(atual, destino.toPose())) return instant(() -> {});

                            Pose fim = destino.toPose();
                            java.util.function.UnaryOperator<Path> head = pa -> {
                                switch (modo) {
                                    case GIRA_NO_TRAJETO: return pa.heading(gira(atual, fim, 1));
                                    case GIRA_CEDO:       return pa.heading(gira(atual, fim, 0.3));
                                    default:              return pa.constant(atual);
                                }
                            };
                            return follow(follower, rota == Rota.RETA
                                    ? head.apply(line(atual, fim))
                                    : AutoRoute.caminho(atual, fim, head));
                        }),
                        waitMs(timeoutSeg * 1000)
                ),
                // para no timeout (race não para o follower); na chegada só segura onde está
                instant(() -> {follower.hold(follower.pose());
                        FinishPath = AutoRoute.chegou(follower.pose(), destino.toPose()); }));
    }

    public boolean HasArrived(){ return FinishPath;}

    // heading de a até b (menor giro) até fimT da rota (1 = rota inteira), depois segura b.
    // Não usa Path.linear do Pedro 3.0.0: com fimT < 1 estoura "t must be between 0 and 1",
    // e ele usa pathCompletion = 1 - t, então gira ao contrário (começa no heading final)
    private static Interpolator gira(Pose a, Pose b, double fimT) {
        double erro = Math.IEEEremainder(b.heading() - a.heading(), 2 * Math.PI);
        return (curva, t) -> Angle.normalize(a.heading() + erro * Math.min(1, t / fimT));
    }
}
