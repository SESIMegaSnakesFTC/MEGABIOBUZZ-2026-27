package org.firstinspires.ftc.teamcode.Mech.Servos;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Mech.ValuesToShoot;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretConfig;

/**
 * Angulo do hood pela distancia ate a HIVE, com trigonometria.
 *
 * 1. Distancia horizontal ate a hive SO pela Limelight (pose 3D das tags; ver update()).
 *    Sem tag da hive na imagem, segura a ultima distancia.
 * 2. Angulo de mira do hood:
 *      angulo = atan( (alturaCell - alturaSaidaBola) / d ) + trimDeg
 * 3. Angulo -> ticks do encoder do hood por REGRA DE TRES entre dois pontos medidos (A e B).
 *
 * Enquanto alguma medida for NaN, update() retorna NaN e o hood fica parado.
 * Unidades: polegadas e graus.
 */
public class HoodAim {

    // ===== Medida oficial (Competition Manual BIOBUZZ TU12, secao 9.6.1) =====
    /** Eixo dos pivos da HIVE: 43.95 in (111.65 cm) acima dos TILES. Referencia para conferir as medidas. */
    public static final double HIVE_PIVOT_HEIGHT_IN = 43.95;

    // ===== MEDIR NO CAMPO (o manual nao da esses numeros no texto) =====
    /** Altura do CENTRO da boca da CELL virada para cima (alvo).
     *  ESTIMATIVA: eixo do pivo (manual). Medir e trocar. */
    public static double cellHeightIn = HIVE_PIVOT_HEIGHT_IN;
    // Altura de cada tag: do .fmap (HiveTracking.getTagHeightIn). Altura da lente: TurretConfig.camHeightIn.
    // Distancia pelas tags (LL-TAG) so liga depois que a inclinacao da camera foi auto-calibrada
    // (TurretConfig.pitchCalibrated) ou se voce MEDIU camPitchDeg e ligou isto:
    public static boolean pitchMedidoNaMao = false;

    // ===== MEDIR NO ROBO =====
    /** Altura em que a bola sai do shooter. ESTIMATIVA: medir e trocar. */
    public static double exitHeightIn = 12.0;

    // ===== Regra de tres: dois pontos do hood (ticks do encoder x angulo de saida da bola) =====
    public static double hoodTicksA = Double.NaN, hoodAngleA = Double.NaN;
    public static double hoodTicksB = Double.NaN, hoodAngleB = Double.NaN;
    /** Limites seguros do hood em ticks. */
    public static double hoodMinTicks = 50, hoodMaxTicks = 450;

    // ===== Sem A/B medidos: regra de tres pela faixa de distancia =====
    // Angulo calculado a nearDistIn -> hoodNearTicks; a farDistIn -> hoodFarTicks; entre eles, proporcional.
    // Se o hood for para o lado ERRADO (perto abaixa em vez de subir), troque near e far.
    public static double nearDistIn = 24, farDistIn = 130;
    public static double hoodNearTicks = 450, hoodFarTicks = 50;

    // ===== Ajuste fino =====
    /** Graus somados ao angulo calculado (a bola cai na trajetoria: normalmente precisa de mais angulo). */
    public static double trimDeg = 0;
    /** Filtro da distancia (0..1). Menor = mais suave, maior = responde mais rapido. */
    public static double distAlpha = 0.12;

    // ===== Suavidade =====
    /** Velocidade maxima do ALVO do hood (ticks/s). Menor = muda o angulo mais devagar. */
    public static double maxHoodTicksPerSec = 200;
    /** Mudancas menores que isso (ticks) sao ignoradas: o hood nao fica "cacando". */
    public static double hoodHoldBandTicks = 6;
    /** Aceleracao maxima do shooter (ticks/s por segundo): a velocidade muda junto com o hood, sem tranco. */
    public static double maxShooterAccel = 500;

    // ===== Saidas (telemetria) =====
    private double distFiltered = Double.NaN;
    private double lastLLDist = Double.NaN;
    private double lastAngleDeg = Double.NaN;
    private double rawTicks = Double.NaN;
    private double lastTicks = Double.NaN;
    private double shooterVel = Double.NaN;
    private boolean usingLimelight = false;
    private String fonte = "-";
    private long lastNs = 0;

    /** Fonte da distancia usada agora (telemetria). */
    public String getFonte() { return fonte; }

    // ===== Distancia SO pela Limelight =====
    /** Filtro por FRAME novo da camera (0..1). Maior = responde mais rapido andando. */
    public static double frameAlpha = 0.35;
    /** Frame que pula mais que isso (in) da distancia atual e suspeito: precisa de 2 seguidos. */
    public static double maxJumpIn = 15;
    /** Boca da hive fica ~3.5 in a frente do painel das tags (60 -> 56.5 no HiveTracking). */
    public static double mouthOffsetIn = 3.5;

    private double lastTs = -1;
    private long lastSeenMs = 0;
    private int jumpFrames = 0;

    /**
     * Chamar todo loop. Distancia SO pela Limelight (sem odometria):
     *   1. LL-3D:  posicao 3D da camera em relacao a cada tag (a Limelight resolve sozinha
     *              pelo tamanho/forma da tag). Nao depende de inclinacao, mapa ou odometria.
     *   2. LL-TAG: tx/ty + altura da tag + inclinacao calibrada (se o 3D nao vier).
     * Sem tag na imagem: SEGURA a ultima distancia (hood e shooter ficam onde estao).
     * Cada frame novo e usado uma vez so (a camera e mais lenta que o loop).
     *
     * @param hoodPos posicao atual do hood (ticks): o alvo comeca daqui, sem salto
     * @return alvo do hood em ticks (suavizado), ou NaN se a Limelight ainda nao viu a hive
     */
    public double update(LLResult r, HiveTracking hive, double headingDeg, double turretDeg, double hoodPos) {
        return update(r, hive, headingDeg, turretDeg, Double.NaN, hoodPos);
    }

    /**
     * Igual ao de cima, mas SEM TAG na imagem usa a distancia dos PODS (odoDistIn).
     * Com tag: distancia pela TAG (Limelight) -> velocidade do shooter e hood seguem a tag.
     */
    public double update(LLResult r, HiveTracking hive, double headingDeg, double turretDeg,
                         double odoDistIn, double hoodPos) {
        long ns = System.nanoTime();
        double dt = lastNs == 0 ? 0 : Math.min((ns - lastNs) / 1e9, 0.1);
        lastNs = ns;
        long now = System.currentTimeMillis();

        boolean frameNovo = r != null && r.isValid() && r.getStaleness() < TurretConfig.maxStaleMs
                && r.getTimestamp() != lastTs;
        if (frameNovo) {
            lastTs = r.getTimestamp();
            double d = limelight3DDistanceIn(r, hive);
            String f = "LL-3D";
            if (Double.isNaN(d)) {
                d = limelightDistanceIn(r, hive, headingDeg, turretDeg);
                f = "LL-TAG";
            }
            lastLLDist = d;
            if (!Double.isNaN(d)) {
                // frame que pula muito: so aceita se o proximo confirmar (reflexo / tag mal lida)
                boolean pulo = !Double.isNaN(distFiltered) && Math.abs(d - distFiltered) > maxJumpIn;
                jumpFrames = pulo ? jumpFrames + 1 : 0;
                if (!pulo || jumpFrames >= 2) {
                    distFiltered = Double.isNaN(distFiltered) || pulo
                            ? d : distFiltered + frameAlpha * (d - distFiltered);
                    jumpFrames = 0;
                    lastSeenMs = now;
                    fonte = f;
                }
            }
        }
        usingLimelight = now - lastSeenMs < 300;
        if (!usingLimelight) {
            if (!Double.isNaN(odoDistIn)) {
                // sem tag: pods, entrando suave (sem degrau na velocidade quando a tag some)
                distFiltered = Double.isNaN(distFiltered) ? odoDistIn
                        : distFiltered + distAlpha * (odoDistIn - distFiltered);
                fonte = "PODS (sem tag)";
            } else {
                fonte = Double.isNaN(distFiltered) ? "SEM TAG (nunca viu)" : "SEM TAG (segurando)";
            }
        }
        return saidas(dt, hoodPos);
    }

    /**
     * Distancia pela ODOMETRIA (pods), ja corrigida pela Limelight. Chamar todo loop.
     * E o modo usado no TeleOp: a Limelight so acerta a pose; hood e shooter seguem os pods.
     */
    public double updateOdo(double odoDistIn, double hoodPos) {
        long ns = System.nanoTime();
        double dt = lastNs == 0 ? 0 : Math.min((ns - lastNs) / 1e9, 0.1);
        lastNs = ns;
        if (!Double.isNaN(odoDistIn)) distFiltered = odoDistIn;   // pods ja sao suaves
        usingLimelight = false;
        fonte = "ODOMETRIA";
        return saidas(dt, hoodPos);
    }

    /** Hood (ticks, suavizado) e shooter (rampa) pela distFiltered. */
    private double saidas(double dt, double hoodPos) {
        // ---- Hood: alvo cru -> limitado em velocidade (sem mudanca brusca de angulo) ----
        lastAngleDeg = angleDeg(distFiltered);
        rawTicks = angleToTicks(lastAngleDeg);
        if (Double.isNaN(rawTicks)) {
            lastTicks = Double.NaN;
        } else {
            if (Double.isNaN(lastTicks)) lastTicks = Double.isNaN(hoodPos) ? rawTicks : hoodPos;
            double diff = rawTicks - lastTicks;
            if (Math.abs(diff) > hoodHoldBandTicks) {
                double step = maxHoodTicksPerSec * dt;
                lastTicks += Math.max(-step, Math.min(step, diff));
            }
        }

        // ---- Shooter: mesma distancia filtrada do hood, com rampa ----
        double velAlvo = Double.isNaN(distFiltered) ? Double.NaN : ValuesToShoot.motorPower(distFiltered);
        if (!Double.isNaN(velAlvo)) {
            if (Double.isNaN(shooterVel)) shooterVel = velAlvo;
            double step = maxShooterAccel * dt;
            shooterVel += Math.max(-step, Math.min(step, velAlvo - shooterVel));
        }
        return lastTicks;
    }

    /** Velocidade do shooter (ticks/s) para a distancia atual, suavizada. NaN se a tabela nao tem valor. */
    public double getShooterVel() { return shooterVel; }
    /** Alvo do hood antes da suavizacao (telemetria). */
    public double getRawTicks() { return rawTicks; }

    /**
     * Distancia horizontal (in) do eixo da turret ate a boca da hive pela POSE 3D de cada tag.
     * camerapose_targetspace: posicao da camera no referencial da tag (y = vertical, a tag e
     * vertical no campo) -> distancia horizontal = hypot(x, z). Pura Limelight.
     * Usa a MEDIANA das tags vistas (uma tag mal lida nao estraga). NaN se nao veio pose 3D.
     */
    public static double limelight3DDistanceIn(LLResult r, HiveTracking hive) {
        if (r == null) return Double.NaN;
        double[] ds = new double[8];
        int n = 0;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (!hive.isTrackedTag(f.getFiducialId()) || n >= ds.length) continue;
            Pose3D p = f.getCameraPoseTargetSpace();
            if (p == null) continue;
            Position pos = p.getPosition().toUnit(DistanceUnit.INCH);
            if (pos.x == 0 && pos.y == 0 && pos.z == 0) continue;   // sem 3D (pipeline sem "full 3D")
            double h = Math.hypot(pos.x, pos.z);
            if (h < 6 || h > 200) continue;
            ds[n++] = h;
        }
        if (n == 0) return Double.NaN;
        java.util.Arrays.sort(ds, 0, n);
        double dCam = (n % 2 == 1) ? ds[n / 2] : 0.5 * (ds[n / 2 - 1] + ds[n / 2]);
        // lente fica camFwd a frente do eixo da turret (apontando para a hive); boca antes das tags
        return dCam + TurretConfig.PoseCorrection.camFwdIn - mouthOffsetIn;
    }

    /** Distancia horizontal (in) do eixo da turret ate a boca da hive pela Limelight. NaN se nao deu. */
    public static double limelightDistanceIn(LLResult r, HiveTracking hive, double headingDeg, double turretDeg) {
        if (r == null || !r.isValid() || r.getStaleness() > TurretConfig.maxStaleMs) return Double.NaN;
        if (!TurretConfig.pitchCalibrated && !pitchMedidoNaMao) return Double.NaN;

        double p = Math.toRadians(TurretConfig.camPitchDeg);
        double c = Math.toRadians(headingDeg + turretDeg);   // direcao da camera no campo
        double soma = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int id = f.getFiducialId();
            if (!hive.isTrackedTag(id)) continue;
            double[] tag = HiveTracking.getTagPosition(id);
            double tz = HiveTracking.getTagHeightIn(id);
            if (tag == null || Double.isNaN(tz)) continue;

            double tx = TurretConfig.txNoCrosshair ? f.getTargetXDegreesNoCrosshair() : f.getTargetXDegrees();
            double ty = TurretConfig.txNoCrosshair ? f.getTargetYDegreesNoCrosshair() : f.getTargetYDegrees();

            // direcao da tag no referencial NIVELADO da camera (camera inclinada p para cima)
            double tanTy = Math.tan(Math.toRadians(ty));
            double frente = Math.cos(p) - tanTy * Math.sin(p);
            double cima = Math.sin(p) + tanTy * Math.cos(p);
            double esquerda = TurretConfig.txSign * Math.tan(Math.toRadians(tx));
            if (cima < 0.02 || frente <= 0) continue;   // tag na altura da camera: conta explode

            // escala pela diferenca de altura (conhecida): vira polegadas
            double s = (tz - TurretConfig.camHeightIn) / cima;
            double fIn = frente * s, lIn = esquerda * s;

            // eixo da turret -> tag, no campo (a lente fica camFwd/camLeft a frente do eixo)
            double fwd = TurretConfig.PoseCorrection.camFwdIn + fIn;
            double lft = TurretConfig.PoseCorrection.camLeftIn + lIn;
            double ex = fwd * Math.cos(c) - lft * Math.sin(c);
            double ey = fwd * Math.sin(c) + lft * Math.cos(c);

            // eixo -> BOCA da hive = eixo -> tag + (tag -> boca). Mesma medida da odometria.
            double hx = ex + (hive.getHiveX() - tag[0]);
            double hy = ey + (hive.getHiveY() - tag[1]);
            soma += Math.hypot(hx, hy);
            n++;
        }
        return n == 0 ? Double.NaN : soma / n;
    }

    /** Angulo (graus, a partir da horizontal) da saida da bola ate a boca da CELL. */
    public static double angleDeg(double distIn) {
        if (Double.isNaN(distIn) || distIn <= 0 || Double.isNaN(cellHeightIn) || Double.isNaN(exitHeightIn)) {
            return Double.NaN;
        }
        return Math.toDegrees(Math.atan2(cellHeightIn - exitHeightIn, distIn)) + trimDeg;
    }

    /**
     * Inverso da regra de tres: ticks do encoder -> angulo de saida (graus).
     * Mostra na telemetria a angulacao REAL do hood. NaN se nao da para calcular.
     */
    public static double ticksToAngle(double ticks) {
        if (Double.isNaN(ticks)) return Double.NaN;
        double tA, aA, tB, aB;
        if (hasMeasuredPoints()) {
            tA = hoodTicksA; aA = hoodAngleA;
            tB = hoodTicksB; aB = hoodAngleB;
        } else {
            tA = hoodNearTicks; aA = angleDeg(nearDistIn);
            tB = hoodFarTicks;  aB = angleDeg(farDistIn);
        }
        if (Double.isNaN(aA) || Double.isNaN(aB) || tA == tB) return Double.NaN;
        return aA + (ticks - tA) * (aB - aA) / (tB - tA);
    }

    /** true quando os dois pontos A e B do hood foram medidos. */
    public static boolean hasMeasuredPoints() {
        return !Double.isNaN(hoodTicksA) && !Double.isNaN(hoodAngleA)
                && !Double.isNaN(hoodTicksB) && !Double.isNaN(hoodAngleB) && hoodAngleA != hoodAngleB;
    }

    /**
     * Regra de tres: angulo -> ticks.
     * Com A e B medidos: reta que passa por eles.
     * Sem A/B: reta entre o angulo a nearDistIn (hoodNearTicks) e a farDistIn (hoodFarTicks).
     */
    public static double angleToTicks(double angleDeg) {
        if (Double.isNaN(angleDeg)) return Double.NaN;
        double tA, aA, tB, aB;
        if (hasMeasuredPoints()) {
            tA = hoodTicksA; aA = hoodAngleA;
            tB = hoodTicksB; aB = hoodAngleB;
        } else {
            tA = hoodNearTicks; aA = angleDeg(nearDistIn);
            tB = hoodFarTicks;  aB = angleDeg(farDistIn);
            if (Double.isNaN(aA) || Double.isNaN(aB) || aA == aB) return Double.NaN;
        }
        double ticks = tA + (angleDeg - aA) * (tB - tA) / (aB - aA);
        return Math.max(hoodMinTicks, Math.min(hoodMaxTicks, ticks));
    }

    // ===== Hood SEM encoder: distancia -> posicao do servo (0 baixo .. 1 cima) =====
    // Robo vai para TRAS (mais longe) -> hood LEVANTA. Vai para FRENTE (mais perto) -> ABAIXA.
    /** Posicao do hood a nearDistIn (perto) e a farDistIn (longe). Entre elas, proporcional. */
    public static double hoodPosPerto = 0.1, hoodPosLonge = 0.9;

    /** Alvo do hood (0..1) pela distancia da Limelight; NaN se ela ainda nao viu a hive. */
    public double getHoodFraction() {
        if (Double.isNaN(distFiltered)) return Double.NaN;
        double t = (distFiltered - nearDistIn) / (farDistIn - nearDistIn);
        t = Math.max(0, Math.min(1, t));
        return hoodPosPerto + t * (hoodPosLonge - hoodPosPerto);
    }

    public double getDistance() { return distFiltered; }
    public double getLimelightDistance() { return lastLLDist; }
    public boolean isUsingLimelight() { return usingLimelight; }
    public double getAngleDeg() { return lastAngleDeg; }
    public double getTicks() { return lastTicks; }
}
