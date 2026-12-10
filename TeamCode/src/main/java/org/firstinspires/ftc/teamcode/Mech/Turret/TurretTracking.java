package org.firstinspires.ftc.teamcode.Mech.Turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.ArrayDeque;


public class TurretTracking {
    public enum State { ODO, TRACK }
    public State state = State.ODO;

    private final TurretController turret;
    private final ArrayDeque<double[]> hist = new ArrayDeque<>(); // {tempoMs, anguloDeg}
    private final ArrayDeque<double[]> poseHist = new ArrayDeque<>(); // {tempoMs, x, y, headingDeg}
    private boolean lastSideUp;
    private boolean sideInit = false;
    private double target = 0;
    private double odoBias = 0;
    private double lastTs = -1;
    private int seen = 0;
    private long lastValidMs = 0;
    private double lastHeading = Double.NaN;
    private long lastHeadingMs = 0;
    private double chassisVelocity = 0;
    private double lastOdoAngle = Double.NaN;
    private long lastOdoNs = 0;
    private double targetVelocity = 0;   // graus/s do alvo relativo ao chassi (giro + translacao)
    private boolean hasBias = false;   // ja teve pelo menos uma medida da visao
    private int lastTagId = -1;
    private double lastTx = Double.NaN;
    private int tagsUsadas = 0;
    private int jumpCount = 0;          // frames seguidos com pulo grande no bias
    private double jumpRef = 0;
    private int rejeitadas = 0;         // frames descartados pelo filtro de pulo
    private double lastMeasBias = Double.NaN;
    private boolean congelado = false;  // bias travado por giro rapido

    // ---------- Odometria primeiro: quando a Limelight pode corrigir ----------
    // A Limelight so corrige depois de ver as tags SEM PARAR por TurretConfig.visionSeeMs (7 s).
    // Corrigiu -> o contador zera e precisa de mais 7 s vendo para a proxima correcao.
    private boolean firstFixDone = false;   // ja fez alguma correcao com a Limelight?
    private long windowUntilMs = 0;         // janela de correcao aberta
    private int fixFrames = 0;              // frames bons na janela atual
    private int fixes = 0;                  // correcoes feitas (telemetria)
    private long seeSinceMs = 0;            // desde quando ve as tags sem parar (0 = nao ve)
    private long lastTagMs = 0;             // ultimo frame com tag da hive

    /** Limelight pode corrigir agora? (so na janela aberta depois de 7 s vendo) */
    public boolean isVisionWindowOpen() {
        return System.currentTimeMillis() < windowUntilMs;
    }

    /** Abre a janela de correcao (chamado sozinho depois de 7 s vendo as tags). */
    public void requestVisionFix() {
        windowUntilMs = System.currentTimeMillis() + TurretConfig.visionFixWindowMs;
        fixFrames = 0;
    }

    /** Texto para a telemetria. */
    public String getVisionStatus() {
        if (isVisionWindowOpen()) return "LL: CORRIGINDO";
        String base = "ODOMETRIA (" + fixes + " correcoes)";
        if (seeSinceMs == 0) return base + " | sem tag";
        long falta = Math.max(0, TurretConfig.visionSeeMs - (System.currentTimeMillis() - seeSinceMs));
        return String.format(java.util.Locale.US, "%s | vendo tag, corrige em %.1f s", base, falta / 1000.0);
    }

    /** Conta o tempo vendo as tags da hive; com 7 s seguidos abre a janela de correcao. */
    private void contaTempoVendo(LLResult r, HiveTracking hive, long now) {
        boolean ve = false;
        if (r != null && r.isValid() && r.getStaleness() < TurretConfig.maxStaleMs) {
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                if (hive.isTrackedTag(f.getFiducialId())) { ve = true; break; }
            }
        }
        if (ve) {
            if (seeSinceMs == 0 || now - lastTagMs > TurretConfig.visionLostMs) seeSinceMs = now;
            lastTagMs = now;
        } else if (now - lastTagMs > TurretConfig.visionLostMs) {
            seeSinceMs = 0;   // perdeu a tag: recomeca a contar
        }
        if (seeSinceMs != 0 && !isVisionWindowOpen() && now - seeSinceMs >= TurretConfig.visionSeeMs) {
            requestVisionFix();
            seeSinceMs = now;   // proxima correcao so depois de mais 7 s vendo
        }
    }
    // Kalman do bias
    private double biasVar = 16.0;      // incerteza do bias (graus^2)
    private long lastKfMs = 0;
    private double lastGain = Double.NaN, lastR = Double.NaN;

    public TurretTracking(TurretController turret) { this.turret = turret; }

    public boolean isLocked() {
        return state == State.TRACK && turret.atTarget(TurretConfig.lockToleranceDeg);
    }

    /*
     * Onde a torreta ESTAVA no instante t (para bater o tx com a posicao da hora da foto).
     * INTERPOLA entre as duas amostras vizinhas: sem isso, girando rapido o erro chega a
     * (velocidade x 1 loop), varios graus.
     */
    private double angleAt(long t) {
        double[] prev = null;
        for (double[] h : hist) {
            if (h[0] >= t) {
                if (prev == null || h[0] <= prev[0]) return h[1];
                double f = (t - prev[0]) / (h[0] - prev[0]);
                return prev[1] + f * (h[1] - prev[1]);   // angulo da turret nao da volta: sem normalizar
            }
            prev = h;
        }
        return prev != null ? prev[1] : turret.angleDeg;
    }

    /* Pose do robo no instante t, interpolada (mesma ideia do angleAt). */
    private double[] poseAt(long t) {
        double[] prev = null;
        for (double[] h : poseHist) {
            if (h[0] >= t) {
                if (prev == null || h[0] <= prev[0]) return h;
                double f = (t - prev[0]) / (h[0] - prev[0]);
                return new double[]{
                        t,
                        prev[1] + f * (h[1] - prev[1]),
                        prev[2] + f * (h[2] - prev[2]),
                        prev[3] + f * normalize180(h[3] - prev[3])
                };
            }
            prev = h;
        }
        return prev;
    }

    private static double normalize180(double deg) {
        return ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }


    /**
     * @param x,y,headingDeg pose de campo do Pinpoint (heading em graus, como na HiveTracking)
     */
    public void update(LLResult r, HiveTracking hive, double x, double y, double headingDeg) {
        long now = System.currentTimeMillis();

        // Hive trocou de lado: o bias e o erro da ODOMETRIA (nao das tags), entao continua valendo.
        // (Antes zerava; com a Limelight desligada a maior parte do tempo, perderia a correcao.)
        lastSideUp = hive.isSideUp();
        sideInit = true;

        double odoAngleDeg = hive.turretAngleDeg(x, y, headingDeg);
        updateTargetVelocity(odoAngleDeg);

        // angleDeg foi lido no turret.update() do loop ANTERIOR: guarda com o horario da leitura
        long angT = turret.angleTimeMs > 0 ? turret.angleTimeMs : now;
        double[] lastAng = hist.peekLast();
        if (lastAng == null || angT > lastAng[0]) hist.addLast(new double[]{angT, turret.angleDeg});
        while (hist.size() > 40) hist.removeFirst();
        poseHist.addLast(new double[]{now, x, y, headingDeg});
        while (poseHist.size() > 40) poseHist.removeFirst();

        boolean fresh = r != null && r.isValid() && r.getStaleness() < TurretConfig.maxStaleMs;
        boolean good = false;

        // ODOMETRIA PRIMEIRO: a Limelight so corrige depois de 7 s vendo as tags sem parar.
        contaTempoVendo(r, hive, now);
        // Ajuste FINO da mira pela camera: sempre que ve as tags (a pose dos pods ja leva a turret
        // perto; a camera tira o erro que sobra). So para logo depois de uma correcao de pose.
        if (now < ignoreUntilMs || !TurretConfig.turretVisionBias) fresh = false;

        if (fresh && r.getTimestamp() != lastTs) {
            double latencyMs = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
            double turretNaFoto = angleAt(now - (long) latencyMs);
            double[] poseFoto = poseAt(now - (long) latencyMs);   // evita erro = giro x latencia
            double px = poseFoto != null ? poseFoto[1] : x;
            double py = poseFoto != null ? poseFoto[2] : y;
            double ph = poseFoto != null ? poseFoto[3] : headingDeg;

            // Cada tag da hive vista vira uma medida de bias: tx medido x tx esperado DAQUELA
            // tag, visto da LENTE (nao do eixo da turret -> sem erro de paralaxe).
            // Media ponderada: tag na borda da imagem (distorcao da lente) pesa menos.
            double somaBias = 0, somaPeso = 0;
            double ref = Double.NaN;
            int n = 0;
            double somaTx = 0;
            int nTx = 0;
            double[] meio = hive.getMiddlePoint();
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                int id = f.getFiducialId();
                if (!hive.isTrackedTag(id)) continue;
                if (TurretConfig.directAim) {
                    // MIRA DIRETA com QUALQUER tag da hive (34..37): onde o MEIO de 35/36 esta na
                    // imagem = tx da tag - (distancia em graus entre a tag e o meio). Assim segue
                    // a tag mesmo vendo so uma, ou so as das pontas.
                    double txD = TurretConfig.txNoCrosshair
                            ? f.getTargetXDegreesNoCrosshair() : f.getTargetXDegrees();
                    double tyD = TurretConfig.txNoCrosshair
                            ? f.getTargetYDegreesNoCrosshair() : f.getTargetYDegrees();
                    double azD = TurretConfig.pitchCorrectionOn() ? levelAzimuthDeg(txD, tyD) : txD;
                    double sep = expectedTxDeg(hive, id, px, py, ph, turretNaFoto)
                            - expectedTxToPoint(meio, px, py, ph, turretNaFoto);
                    somaTx += TurretConfig.txSign * azD - normalize180(sep);
                    nTx++;
                    lastTagId = id;
                    lastTx = txD;
                    n++;
                    if (n == 1) ref = 0;
                    somaPeso += 1;
                    continue;
                }
                // mira no MEIO das 2 tags centrais (35/36 na hive vermelha de baixo); as das pontas
                // (34/37) puxavam a mira torta
                if (TurretConfig.onlyMiddleTags && !HiveTracking.isMiddleTag(id)) continue;

                // NoCrosshair: angulo pelo centro otico, sem o offset do crosshair da Limelight
                // (a conta ja e geometrica; um crosshair deslocado deixava a mira torta)
                double tx = TurretConfig.txNoCrosshair
                        ? f.getTargetXDegreesNoCrosshair() : f.getTargetXDegrees();
                double ty = TurretConfig.txNoCrosshair
                        ? f.getTargetYDegreesNoCrosshair() : f.getTargetYDegrees();
                double az = TurretConfig.pitchCorrectionOn() ? levelAzimuthDeg(tx, ty) : tx;
                double b = normalize180(TurretConfig.txSign * az
                        - expectedTxDeg(hive, id, px, py, ph, turretNaFoto));
                double k = az / TurretConfig.edgeTxDeg;
                double w = 1.0 / (1.0 + k * k);

                // media "circular": soma em relacao a primeira medida, evita bug perto de +-180
                if (n == 0) ref = b;
                somaBias += w * normalize180(b - ref);
                somaPeso += w;
                n++;

                lastTagId = id;
                lastTx = tx;
                somaTx += TurretConfig.txSign * az;
                nTx++;
            }

            camCenterErrDeg = nTx > 0 ? somaTx / nTx : Double.NaN;
            if (n > 0) {
                lastTs = r.getTimestamp();
                tagsUsadas = n;

                // Bias = quanto a odometria esta errada em relacao a visao.
                // Ele continua valendo quando a tag some, entao a odometria fica "recalibrada".
                lastMeasBias = normalize180(ref + somaBias / somaPeso);
                if (TurretConfig.directAim && nTx >= 1) {
                    // MIRA DIRETA: 35 e 36 na imagem -> centraliza o MEIO delas na camera.
                    // A camera esta na turret: meio no centro da imagem = turret apontada pro meio.
                    // Nao depende de pose, mapa nem paralaxe. Guardado como bias em cima da
                    // odometria, entao acompanha o robo andando e vale quando a tag some.
                    double alvoFoto = turretNaFoto + somaTx / nTx;
                    double meas = normalize180(alvoFoto - hive.turretAngleDeg(px, py, ph));
                    odoBias = hasBias
                            ? normalize180(odoBias + TurretConfig.directAlpha * normalize180(meas - odoBias))
                            : meas;
                    hasBias = true;
                    good = true;
                    seen++;
                    lastValidMs = now;
                } else if (acceptBias(lastMeasBias, n, somaPeso, now)) {
                    good = true;
                    seen++;
                    lastValidMs = now;
                } else {
                    good = seen > 0;   // frame suspeito: nao mexe no bias nem no estado
                }
            }
        } else if (fresh) {
            good = seen > 0;   // mesmo frame de antes (loop mais rapido que a camera): nao conta de novo
        }
        if (!good) seen = 0;

        // estado
        if (good && seen >= TurretConfig.confirmFrames) {
            state = State.TRACK;
        } else if (now - lastValidMs > TurretConfig.lostTimeoutMs) {
            state = State.ODO;
        }

        // leadSec: mira um pouco a frente na direcao do giro (compensa o atraso do loop + motor)
        target = odoAngleDeg + targetVelocity * TurretConfig.leadSec
                + odoBias + TurretConfig.aimTrimDeg
                + (TurretConfig.directAim ? 0 : hive.extraAimDeg(x, y, headingDeg))
                + searchOffset(now);
        turret.setTarget(target);
    }


    /**
     * Converte (tx, ty) da camera INCLINADA em angulo horizontal real (no plano do chao).
     * Camera inclinada p para cima: frente nivelada = cos(p) - tan(ty)*sin(p); lado = tan(tx).
     */
    static double levelAzimuthDeg(double txDeg, double tyDeg) {
        double p = Math.toRadians(TurretConfig.camPitchDeg);
        double lado = Math.tan(Math.toRadians(txDeg));
        double frente = Math.cos(p) - Math.tan(Math.toRadians(tyDeg)) * Math.sin(p);
        if (frente <= 1e-3) return txDeg;   // geometria impossivel: nao corrige
        return Math.toDegrees(Math.atan2(lado, frente));
    }

    /**
     * tx (graus, anti-horario +) em que a tag DEVERIA aparecer, visto da lente da camera.
     * A lente fica camFwdIn a frente do eixo da turret; usar o eixo daria erro de paralaxe
     * nas tags fora do centro (cresce perto da hive).
     */
    private static double expectedTxDeg(HiveTracking hive, int id,
                                        double x, double y, double headingDeg, double turretDeg) {
        return expectedTxToPoint(hive.tagPointOrHive(id), x, y, headingDeg, turretDeg);
    }

    /** Angulo em que um ponto do campo aparece na camera (tx esperado). */
    private static double expectedTxToPoint(double[] p,
                                            double x, double y, double headingDeg, double turretDeg) {
        double[] axis = HiveTracking.turretAxis(x, y, headingDeg);
        double cam = Math.toRadians(headingDeg + turretDeg);
        double fwd = TurretConfig.PoseCorrection.camFwdIn;
        double left = TurretConfig.PoseCorrection.camLeftIn;
        double cx = axis[0] + fwd * Math.cos(cam) - left * Math.sin(cam);
        double cy = axis[1] + fwd * Math.sin(cam) + left * Math.cos(cam);
        double bearing = Math.toDegrees(Math.atan2(p[1] - cy, p[0] - cx));
        return normalize180(bearing - headingDeg - turretDeg);
    }

    /**
     * Atualiza o bias com uma medida nova. Retorna false se a medida foi descartada.
     * - Primeira medida: pega direto.
     * - Pulo grande (> biasJumpDeg): so aceita depois de biasJumpConfirm frames seguidos
     *   concordando entre si (um reflexo ou frame borrado nao puxa a mira).
     * - Normal: filtro com alpha, mais suave com a turret girando rapido.
     */
    private boolean acceptBias(double meas, int nTags, double somaPeso, long now) {
        // Girando rapido (chassi ou turret): a foto borra e qualquer erro de tempo vira graus.
        // A odometria (IMU do Pinpoint) e precisa no giro -> segura o bias e so corrige parado/devagar.
        congelado = hasBias && (Math.abs(chassisVelocity) > TurretConfig.freezeTurnDegPerSec
                || Math.abs(turret.velDegPerSec) > TurretConfig.freezeTurretDegPerSec);
        if (congelado) return false;

        // Incerteza desta medida (graus^2): menos tags/tag na borda -> maior;
        // girando -> maior (qualquer erro de tempo vira erro de angulo)
        double turnSig = TurretConfig.kfTurnSigmaPerDegS
                * (Math.abs(chassisVelocity) + Math.abs(turret.velDegPerSec));
        double R = TurretConfig.kfMeasSigmaDeg * TurretConfig.kfMeasSigmaDeg / Math.max(somaPeso, 0.25)
                + turnSig * turnSig;
        lastR = R;

        if (!hasBias) {
            odoBias = meas;
            biasVar = R;
            lastKfMs = now;
            hasBias = true;
            jumpCount = 0;
            return true;
        }

        if (TurretConfig.useKalman) {
            // previsao: o erro da odometria pode ter andado desde a ultima medida
            double dt = Math.max(0, (now - lastKfMs) / 1000.0);
            lastKfMs = now;
            biasVar = Math.min(biasVar + TurretConfig.kfDriftSigmaDegPerSqrtS
                    * TurretConfig.kfDriftSigmaDegPerSqrtS * dt, 16.0);

            double y = normalize180(meas - odoBias);
            double S = biasVar + R;
            if (y * y <= TurretConfig.kfGateSigma * TurretConfig.kfGateSigma * S) {
                double K = biasVar / S;   // ganho otimo: confianca no bias x confianca na medida
                // passo maximo por frame: corrige em alguns frames, sem passar do ponto
                double passo = Math.max(-TurretConfig.maxBiasStepDeg,
                        Math.min(TurretConfig.maxBiasStepDeg, K * y));
                odoBias = normalize180(odoBias + passo);
                biasVar = (1 - K) * biasVar;
                lastGain = K;
                jumpCount = 0;
                return true;
            }
            // fora do esperado: cai na confirmacao de pulo abaixo (com o mesmo criterio)
        }

        double diff = normalize180(meas - odoBias);
        if (TurretConfig.useKalman || Math.abs(diff) > TurretConfig.biasJumpDeg) {
            if (jumpCount > 0 && Math.abs(normalize180(meas - jumpRef)) > TurretConfig.biasJumpDeg / 2) {
                jumpCount = 0;   // nao bate com os pulos anteriores: recomeca
            }
            if (jumpCount == 0) jumpRef = meas;
            jumpCount++;
            if (jumpCount < TurretConfig.biasJumpConfirm) {
                rejeitadas++;
                return false;
            }
            // varios frames concordam: quem estava errado era o bias. Anda no maximo
            // maxBiasStepDeg agora; a incerteza fica alta e os proximos frames completam.
            odoBias = normalize180(odoBias + Math.max(-TurretConfig.maxBiasStepDeg,
                    Math.min(TurretConfig.maxBiasStepDeg, normalize180(meas - odoBias))));
            biasVar = 16.0;
            lastKfMs = now;
            jumpCount = 0;
            return true;
        }
        jumpCount = 0;
        double a = Math.abs(turret.velDegPerSec) > TurretConfig.movingTurretDegPerSec
                ? TurretConfig.alphaMoving : TurretConfig.alpha;
        if (nTags == 1) a *= TurretConfig.singleTagAlphaScale;
        odoBias = normalize180(odoBias + a * diff);
        return true;
    }

    /**
     * Chamar quando o VisionPoseCorrector corrigir a pose do Pinpoint.
     * O bias foi medido em cima da pose ANTIGA; manter aplicaria a correcao duas vezes.
     * A proxima medida da visao reconstroi o bias direto (hasBias = false).
     */
    // ---------- BUSCA: perdeu a tag -> volta reto para a hive e, se nao achar, varre ----------
    private boolean buscando = false;
    private long buscaInicioMs = 0;

    /** true se a turret esta varrendo procurando as tags. */
    public boolean isBuscando() { return buscando; }

    /**
     * Sem tag por searchDelayMs: primeiro fica RETA na hive (odometria + ultima correcao).
     * Ainda sem tag: varre para os dois lados em volta da hive, abrindo aos poucos, ate achar.
     * Achou: o offset volta a 0 e a mira direta centraliza 35/36.
     */
    private double searchOffset(long now) {
        // perdido = nenhuma tag da hive na imagem (nao depende do filtro aceitar o frame)
        boolean perdido = now - lastTagMs > TurretConfig.searchDelayMs;
        if (!TurretConfig.searchOn || !perdido) { buscando = false; return 0; }
        if (!buscando) { buscando = true; buscaInicioMs = now; }
        double t = (now - buscaInicioMs) / 1000.0 - TurretConfig.searchHoldSec;   // fica reto antes
        if (t <= 0) return 0;
        double periodo = TurretConfig.searchPeriodSec;
        // amplitude cresce a cada volta: 1a volta perto, depois mais aberto (ate searchAmpDeg)
        int volta = (int) (t / periodo);
        double amp = Math.min(TurretConfig.searchAmpDeg, TurretConfig.searchAmpDeg * (volta + 1) / 3.0);
        // onda triangular: 0 -> +amp -> 0 -> -amp -> 0 (comeca e termina no centro, sem tranco)
        double f = (t % periodo) / periodo;
        double tri = f < 0.25 ? 4 * f : f < 0.75 ? 2 - 4 * f : 4 * f - 4;
        return amp * tri;
    }

    private double camCenterErrDeg = Double.NaN;
    /** Quanto o MEIO das tags centrais (35/36) esta fora do centro da camera (graus). ~0 = mira certa. */
    public double getCamCenterErrDeg() { return camCenterErrDeg; }

    public void onPoseCorrected() {
        // NAO zera mais o bias: a correcao de pose nao mexe no heading, entao o erro de angulo que
        // a camera ja tinha achado continua valendo. Zerar fazia a turret voltar TORTA a cada
        // correcao (a cada 7 s) e ir reacertando devagar. O resto a camera ajusta nos proximos frames.
        jumpCount = 0;
        lastOdoAngle = Double.NaN;   // o salto da pose nao vira pico no targetVelocity
        // O historico tinha as poses ANTIGAS: comparar as proximas fotos com elas media o erro
        // inteiro de novo e a turret corrigia DUAS vezes (virava demais). Limpa, e ignora as
        // fotos tiradas antes da correcao (ainda chegando por causa da latencia).
        poseHist.clear();
        ignoreUntilMs = System.currentTimeMillis() + 250;
        // pose corrigida: fecha a janela; a proxima so depois de mais 7 s vendo as tags
        windowUntilMs = 0;
        firstFixDone = true;
        fixes++;
    }

    private long ignoreUntilMs = 0;

    public void updateHeading(double headingDeg) {
        long rn = System.currentTimeMillis();
        if (Double.isNaN(lastHeading)) {
            lastHeading = headingDeg;
            lastHeadingMs = rn;
            return;
        }

        double dt = Math.max((rn - lastHeadingMs) / 1000.0, 1e-3); // CORRIGIDO: 1000.0
        double df = headingDeg - lastHeading;
        while (df > 180) df -= 360;
        while (df < -180) df += 360;

        lastHeading = headingDeg;
        lastHeadingMs = rn;

        double raw = TurretConfig.headingSign * df / dt;
        chassisVelocity = 0.5 * chassisVelocity + 0.5 * raw;
    }

    /* Derivada do angulo da odometria (sem o bias, para nao dar pico quando a visao corrige). */
    private void updateTargetVelocity(double odoAngleDeg) {
        long ns = System.nanoTime();
        if (Double.isNaN(lastOdoAngle)) {
            lastOdoAngle = odoAngleDeg;
            lastOdoNs = ns;
            return;
        }
        double dt = Math.max((ns - lastOdoNs) / 1e9, 1e-3);
        double raw = normalize180(odoAngleDeg - lastOdoAngle) / dt;
        lastOdoAngle = odoAngleDeg;
        lastOdoNs = ns;
        targetVelocity += TurretConfig.targetVelAlpha * (raw - targetVelocity);
    }

    public double getChassisVelocity() { return chassisVelocity; }
    /** Velocidade do alvo em graus/s: passar para turret.update(). */
    public double getTargetVelocity() { return targetVelocity; }
    public double getOdoBias() { return odoBias; }
    public double getTarget() { return target; }
    public int getLastTagId() { return lastTagId; }
    public double getLastTx() { return lastTx; }
    public int getSeen() { return seen; }
    /** Quantas tags da hive entraram na ultima medida. */
    public int getTagsUsadas() { return tagsUsadas; }
    /** Frames descartados pelo filtro de pulo (se subir sem parar, biasJumpDeg esta apertado). */
    public int getRejeitadas() { return rejeitadas; }
    /** true = girando rapido, a visao nao esta mexendo no bias. */
    public boolean isCongelado() { return congelado; }
    /** Incerteza atual da mira pela visao (graus, 1 desvio padrao). */
    public double getBiasSigmaDeg() { return Math.sqrt(biasVar); }
    /** Ganho do Kalman na ultima medida (0 = ignorou, 1 = pegou direto). */
    public double getLastGain() { return lastGain; }
    /** Bias medido no ultimo frame (antes do filtro). */
    public double getLastMeasBias() { return lastMeasBias; }

    public void reset() {
        state = State.ODO;
        seen = 0;
        hist.clear();
        poseHist.clear();
        sideInit = false;
        odoBias = 0;
        hasBias = false;
        lastTagId = -1;
        lastTx = Double.NaN;
        tagsUsadas = 0;
        jumpCount = 0;
        rejeitadas = 0;
        lastMeasBias = Double.NaN;
        congelado = false;
        firstFixDone = false;   // bias zerado: precisa da 1a correcao de novo
        windowUntilMs = 0;
        fixFrames = 0;
        lastValidMs = 0;
        target = turret.angleDeg;
        turret.setTarget(turret.angleDeg);
        lastHeading = Double.NaN;
        chassisVelocity = 0;
        lastOdoAngle = Double.NaN;
        targetVelocity = 0;
    }
}