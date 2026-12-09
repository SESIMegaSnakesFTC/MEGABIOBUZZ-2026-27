package org.firstinspires.ftc.teamcode.Autonomous.pedro;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.UnaryOperator;

/**
 * Cálculo de rota (sem Follower): menor caminho pelos cantos sem cruzar o meio.
 * Usada por AutoPathTeleOp (botões) e AutoPathAuto (autônomo).
 */
public final class AutoRoute {

    private AutoRoute() {}

    private static final PoseFactory p = PoseFactory.degrees();

    // cantos da arena (contorna pela borda, evita o meio)
    public static final Pose[] CORNERS = {
            p.of(20.5, 21, 0),    // inferior esquerdo
            p.of(115    , 21, 0),   // inferior direito
            p.of(24, 117.5, 0),   // superior esquerdo
            p.of(115, 118, 0)   // superior direito
    };

    // MEDIR: zona proibida no meio (estruturas + margem do robô), em polegadas
    // shortcut: retângulo chutado por dentro dos cantos, trocar pelas medidas reais
    static final double X_MIN = 30, X_MAX = 112, Y_MIN = 30, Y_MAX = 112;

    // saídas do meio: robô passa por baixo da hive entre elas
    private static final Pose RED_MID = HiveTracking.StartPose.RED_MIDDLE.toPose();
    private static final Pose BLUE_MID = HiveTracking.StartPose.BLUE_MIDDLE.toPose();
    static final double MARGEM_MID = 5; // polegadas

    // curva nos corners: começa R_CURVA pol. antes e termina R_CURVA pol. depois (maior = mais rápido)
    // por fora do corner ela abre no máx. ~R_CURVA/27 pol. (24 -> ~0.9) na direção da parede/flower
    static final double R_CURVA = 24;
    // quanto o meio da curva passa por dentro do corner (0 = em cima do corner)
    public static  double CORTE = 1;

    /** TeleOp: path único atual -> destino (não para nos cantos), heading travado no da pose atual. */
    public static Path caminho(Pose atual, Pose destino) {
        return caminho(atual, destino, pa -> pa.constant(atual));
    }

    /** Igual ao de cima, mas quem chama escolhe como o heading muda (autônomo). */
    public static Path caminho(Pose atual, Pose destino, UnaryOperator<Path> heading) {
        // mid -> outro mid: reta direta por baixo da hive
        boolean cruzaMid = (perto(atual, RED_MID) && perto(destino, BLUE_MID))
                || (perto(atual, BLUE_MID) && perto(destino, RED_MID));

        List<Pose> r = cruzaMid ? new ArrayList<>(Arrays.asList(atual, destino)) : rota(atual, destino);
        List<Path> trechos = new ArrayList<>();
        Pose ini = r.get(0);
        for (int k = 1; k < r.size() - 1; k++) {
            Pose[] c = curva(r.get(k - 1), r.get(k), r.get(k + 1));
            if (c == null) { trechos.add(line(ini, r.get(k))); ini = r.get(k); continue; }
            trechos.add(line(ini, c[0]));
            trechos.add(curve(c));
            ini = c[3];
        }
        trechos.add(line(ini, r.get(r.size() - 1)));

        return heading.apply(path(trechos.toArray(new Path[0])));
    }

    // quina -> cúbica tangente às duas retas (sem frear), com o meio passando no corner
    // (ou CORTE pol. por dentro). null = curva entraria na zona proibida: fica a quina
    static Pose[] curva(Pose ant, Pose c, Pose prox) {
        double l1 = dist(ant, c), l2 = dist(c, prox);
        if (l1 < 1 || l2 < 1) return null;
        double d1x = (c.x() - ant.x()) / l1, d1y = (c.y() - ant.y()) / l1;   // direção de chegada
        double d2x = (prox.x() - c.x()) / l2, d2y = (prox.y() - c.y()) / l2; // direção de saída
        double dd = Math.hypot(d1x - d2x, d1y - d2y); // 0 = reta, 2 = meia-volta
        if (dd < 0.05) return null;

        // r <= 45% de cada reta: curvas de quinas vizinhas não se sobrepõem
        double r = Math.min(R_CURVA, 0.45 * Math.min(l1, l2));
        // s escolhido para B(0.5) cair exatamente no corner (menos CORTE)
        double s = Math.max(0, 4 * r / 3 - 8 * CORTE / (3 * dd));
        double ax = c.x() - r * d1x, ay = c.y() - r * d1y;
        double bx = c.x() + r * d2x, by = c.y() + r * d2y;
        Pose[] pts = {
                new Pose(ax, ay), new Pose(ax + s * d1x, ay + s * d1y),
                new Pose(bx - s * d2x, by - s * d2y), new Pose(bx, by)
        };
        for (int i = 0; i <= 20; i++) if (dentro(bezier(pts, i / 20.0))) return null;
        return pts;
    }

    // ponto da cúbica em t
    static Pose bezier(Pose[] p, double t) {
        double u = 1 - t, k0 = u * u * u, k1 = 3 * u * u * t, k2 = 3 * u * t * t, k3 = t * t * t;
        return new Pose(k0 * p[0].x() + k1 * p[1].x() + k2 * p[2].x() + k3 * p[3].x(),
                k0 * p[0].y() + k1 * p[1].y() + k2 * p[2].y() + k3 * p[3].y());
    }

    /** Menor rota inicio -> (cantos) -> destino só com retas que não cruzam o meio (Dijkstra). */
    static List<Pose> rota(Pose inicio, Pose destino) {
        // no meio: sai pelo MIDDLE mais próximo, depois segue pelos cantos
        if (dentro(inicio)) {
            Pose mid = dist(inicio, RED_MID) < dist(inicio, BLUE_MID) ? RED_MID : BLUE_MID;
            // destino já é o MIDDLE: evita trecho de comprimento zero
            if (perto(destino, mid)) return new ArrayList<>(Arrays.asList(inicio, destino));
            List<Pose> r = rota(mid, destino);
            r.add(0, inicio);
            return r;
        }
        // nós: 0 = início, 1..4 = cantos, 5 = destino
        Pose[] nos = new Pose[CORNERS.length + 2];
        nos[0] = inicio;
        System.arraycopy(CORNERS, 0, nos, 1, CORNERS.length);
        nos[nos.length - 1] = destino;
        int n = nos.length;

        double[] custo = new double[n];
        int[] veio = new int[n];
        boolean[] feito = new boolean[n];
        Arrays.fill(custo, Double.MAX_VALUE);
        Arrays.fill(veio, -1);
        custo[0] = 0;

        for (int it = 0; it < n; it++) {
            int u = -1;
            for (int k = 0; k < n; k++)
                if (!feito[k] && custo[k] < Double.MAX_VALUE && (u < 0 || custo[k] < custo[u])) u = k;
            if (u < 0) break;
            feito[u] = true;
            for (int v = 0; v < n; v++) {
                if (feito[v] || !livre(nos[u], nos[v])) continue;
                double c = custo[u] + dist(nos[u], nos[v]);
                if (c < custo[v]) { custo[v] = c; veio[v] = u; }
            }
        }

        List<Pose> r = new ArrayList<>();
        // sem rota (não deve acontecer): vai reto
        if (veio[n - 1] < 0) { r.add(inicio); r.add(destino); return r; }
        for (int k = n - 1; k >= 0; k = veio[k]) r.add(0, nos[k]);
        return r;
    }

    // reta não cruza a zona proibida. Ponta dentro da zona libera (precisa entrar/sair)
    static boolean livre(Pose a, Pose b) {
        if (dentro(a) || dentro(b)) return true;
        // Liang-Barsky: recorta a reta no retângulo
        double dx = b.x() - a.x(), dy = b.y() - a.y();
        double[] pp = {-dx, dx, -dy, dy};
        double[] qq = {a.x() - X_MIN, X_MAX - a.x(), a.y() - Y_MIN, Y_MAX - a.y()};
        double t0 = 0, t1 = 1;
        for (int k = 0; k < 4; k++) {
            if (pp[k] == 0) {
                if (qq[k] < 0) return true; // paralela e fora
            } else {
                double t = qq[k] / pp[k];
                if (pp[k] < 0) t0 = Math.max(t0, t);
                else t1 = Math.min(t1, t);
            }
        }
        return t0 > t1;
    }

    /** Já está no local (< 1 in): trecho de comprimento zero quebraria o path. */
    static boolean chegou(Pose a, Pose b) {
        return dist(a, b) < 1;
    }

    private static double dist(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    // a até MARGEM_MID de b, em qualquer direção
    private static boolean perto(Pose a, Pose b) {
        return dist(a, b) <= MARGEM_MID;
    }

    private static boolean dentro(Pose q) {
        return q.x() > X_MIN && q.x() < X_MAX && q.y() > Y_MIN && q.y() < Y_MAX;
    }
}
