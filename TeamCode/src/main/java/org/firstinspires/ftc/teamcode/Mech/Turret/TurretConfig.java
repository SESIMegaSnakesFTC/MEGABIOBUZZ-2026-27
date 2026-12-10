package org.firstinspires.ftc.teamcode.Mech.Turret;


public class TurretConfig {

    // >>> Mecanica <<<
    public static double ticksPerRev = 8192;
    public static double gearRatio = 44.0 / 12.0;  // reducao 4 e 5

    // >>> Variaveis de Ajuste <<<
    public static double kP = 0.028;     // era 0.0179. Se oscilar (vai e volta), descer para 0.024
    public static double kD = 0.0009;    // era 0.00061; subiu junto com o kP para nao oscilar
    public static double kS = 0.0118;     // medir com a TurretTunning (potencia minima que move)
    public static double kV = 0.0014;   // ~ 1 / velocidade maxima da turret (graus/s)

    // Filtro da velocidade do alvo (0..1). Maior = responde rapido, porem com mais ruido.
    public static double targetVelAlpha = 0.35167;

    // ---------- Limites e zona morta ----------

    public static double minDeg = -200, maxDeg = 200;

    // 1 tick do encoder = ~0.68 graus; zona morta menor que isso faz a turret ficar "cacando"
    public static double deadbandDeg = 0.5;   // erro aceito parado (era 1.0): mira mais certinha
    public static double maxPower = 0.92;
    public static double nominalV = 12.0;

    // ---------- Visao / tracking ----------
    public static double alpha = 0.6;
    // ODOMETRIA PRIMEIRO: a Limelight so corrige na 1a vez que ve as tags e quando o piloto
    // aperta options no gamepad2. Cada correcao junta visionFixFrames frames bons e fecha.
    public static int visionFixFrames = 5;
    /** Tempo maximo da janela aberta pelo options (ms). Sem tag nesse tempo: nao corrige. */
    public static long visionFixWindowMs = 2500;
    /** A Limelight so corrige depois de ver as tags SEM PARAR por esse tempo (ms). */
    public static long visionSeeMs = 7000;
    /** false = a Limelight NAO mexe direto na mira da turret: so corrige a pose dos pods,
     *  e turret, hood e shooter seguem a pose. true = volta a corrigir a mira pela camera. */
    /** true = ajuste fino da mira so pelas 2 tags do MEIO (35/36...), mira entre elas. */
    public static boolean onlyMiddleTags = true;
    /** MIRA DIRETA: vendo 35 e 36, centraliza o meio delas na camera (sem conta de pose). */
    public static boolean directAim = true;
    /** Rapidez da mira direta por frame (0..1). Maior = acerta mais rapido; menor = mais liso. */
    public static double directAlpha = 0.7;
    /** Graus somados na mira (+ = gira para um lado). Use se a bola sair sempre pro mesmo lado. */
    public static double aimTrimDeg = 0;
    // ---- BUSCA quando perde as tags ----
    public static boolean searchOn = true;
    /** Sem tag por esse tempo (ms) -> entra em busca. */
    public static long searchDelayMs = 400;
    /** Primeiro fica RETO na hive por esse tempo (s) antes de varrer. */
    public static double searchHoldSec = 0.6;
    /** Quanto varre para cada lado no maximo (graus) e tempo de uma varrida ida+volta (s). */
    public static double searchAmpDeg = 35, searchPeriodSec = 1.6;
    public static boolean turretVisionBias = true;   // camera faz o ajuste fino da mira sempre que ve as tags
    /** Tag sumiu por mais que isso (ms): o contador dos 7 s recomeca. */
    public static long visionLostMs = 300;
    /** Correcao maxima da mira por frame da Limelight (graus). Menor = corrige mais devagar, sem passar. */
    public static double maxBiasStepDeg = 2.0;
    // Filtro do bias com a turret girando rapido (imagem borrada + latencia pesam mais)
    public static double alphaMoving = 0.25;
    public static double movingTurretDegPerSec = 120;
    // Medida que pula mais que isso do bias atual e suspeita (reflexo, tag errada, borrao).
    // So e aceita se biasJumpConfirm frames seguidos concordarem entre si.
    public static double biasJumpDeg = 5.0;
    public static int biasJumpConfirm = 3;
    // Acima disso a visao NAO mexe no bias (so a odometria mira). Evita o drift girando rapido.
    public static double freezeTurnDegPerSec = 90;     // giro do chassi
    public static double freezeTurretDegPerSec = 150;  // giro da turret
    // Mira adiantada (s) na direcao do giro. 0 = desliga. Turret atrasada no giro -> subir; passando -> descer.
    public static double leadSec = 0;   // antecipacao do giro DESLIGADA (era 0.03)
    // Inclinacao da Limelight para CIMA, a partir da HORIZONTAL (graus). MEDIR com app de nivel.
    // Com a camera inclinada, o tx de uma tag fora do centro e MENOR que o angulo real no chao:
    // as tags da ponta (ex.: 34) puxavam a mira torta. Usado tambem no HoodAim (distancia).
    public static double camPitchDeg = 55;
    // true = corrige o tx pela inclinacao. DESLIGADO ate medir camPitchDeg (55 parece errado
    // e foi suspeito do drift). Depois de medir, ligar e testar.
    public static boolean txPitchCorrection = false;
    // AUTO-CALIBRACAO (CameraAutoCal): robo PARADO vendo as tags -> mede a inclinacao sozinho
    // e grava em camPitchDeg. Depois de calibrado, a correcao de inclinacao liga sozinha.
    public static boolean autoPitch = true;
    public static boolean pitchCalibrated = false;   // preenchido em tempo real; nao mexer
    /** Altura do centro da lente da Limelight (in). 34,09 cm medido. */
    public static double camHeightIn = 34.09 / 2.54;

    /** Correcao de inclinacao ativa agora? (ligada na mao OU auto-calibrada) */
    public static boolean pitchCorrectionOn() {
        return txPitchCorrection || (autoPitch && pitchCalibrated);
    }

    // ---------- Filtro de Kalman do bias (TurretTracking) ----------
    // Em vez de um alpha fixo, o filtro pesa cada medida pela confianca dela:
    // mais tags, robo parado e tag no centro = confia mais; girando/uma tag/borda = confia menos.
    public static boolean useKalman = true;
    /** Ruido de UMA tag num frame bom (graus, desvio padrao). */
    public static double kfMeasSigmaDeg = 1.2;
    /** Quanto o erro da odometria pode andar por segundo (graus / raiz(s)). */
    public static double kfDriftSigmaDegPerSqrtS = 0.6;
    /** Extra de incerteza no bias por grau/s de giro do chassi. */
    public static double kfTurnSigmaPerDegS = 0.01;
    /** Medida a mais de N desvios do esperado = suspeita (vai para a confirmacao de pulo). */
    public static double kfGateSigma = 3.5;

    // true = usa o tx SEM o crosshair da Limelight. DESLIGADO (volta ao tx normal, como antes):
    // se o crosshair foi calibrado de proposito, ele corrige a mira.
    public static boolean txNoCrosshair = false;
    // So 1 tag vista (geralmente a da ponta): confia menos (alpha x isso)
    public static double singleTagAlphaScale = 0.4;
    // Tags muito na borda da imagem (|tx| grande) tem distorcao da lente -> peso menor
    public static double edgeTxDeg = 20.0;
    public static double lockToleranceDeg = 2;
    // Mira extra com o robo no lado da outra alianca (HiveTracking.extraAimDeg). 0 = desliga.
    public static double oppositeSideExtraDeg = 4.5;
    public static long maxStaleMs = 110;
    public static long lostTimeoutMs = 300;
    public static int confirmFrames = 3;
    // tx+ = tag a DIREITA da mira -> turret (anti-horario +) precisa DIMINUIR o angulo -> -1.
    // Com +1 o bias realimenta e a turret dispara para o lado errado ao ligar.
    // Teste: tracking OFF, girar com gatilho ate "Turret ang" subir -> "tx" tem que SUBIR.
    // So usar +1 se a Limelight estiver de cabeca para baixo sem flip na imagem.
    public static int txSign = -1;
    // Sinal do giro do chassi (so para getChassisVelocity/telemetria).
    // O feedforward agora usa a velocidade do alvo (TurretTracking.getTargetVelocity).
    public static int headingSign = 1;

    // A HiveTracking assume angulo da turret ANTI-HORARIO positivo (visto de cima).
    // Teste: tracking desligado, aperte o gatilho DIREITO -> "Angulo" na telemetria sobe.
    // Se a turret girar no sentido HORARIO, deixe true. Inverte potencia E encoder juntos.
    public static boolean turretReversed = true;

    /** Ticks do encoder por grau de giro da TORRETA. Ex.: 28 * 18.88 / 360 = 1.47 */
    public static double ticksPerDeg() {
        return ticksPerRev * gearRatio / 360.0;
    }

    /**
     * Correcao da pose do Pinpoint pela Limelight (VisionPoseCorrector).
     * Unidades: polegadas, graus, ms (mesmo padrao da HiveTracking / Pinpoint).
     * As POSICOES das tags ficam no field map (.fmap) da Limelight, nao aqui.
     */
    public static class PoseCorrection {

        // ---------- Agendamento ----------
        /** Intervalo minimo entre duas correcoes aplicadas (ms). */
        public static long correctionIntervalMs = 4000;
        /** Medidas boas na janela necessarias para corrigir. */
        public static int minSamplesPerCorrection = 3;
        /** Medidas mais velhas que isso saem da janela (ms). */
        public static long sampleMaxAgeMs = 2000;

        // ---------- Quanto corrigir ----------
        /** Fracao do erro medio de posicao aplicada por correcao (0..1). 1 = pula direto. */
        public static double positionGain = 0.8;   // pose nova = 80% Limelight + 20% pods
        /** Corrigir heading pela visao? Comecar false: o IMU do Pinpoint costuma ser melhor. */
        public static boolean correctHeading = false;
        public static double headingGain = 0.3;

        // ---------- Criterios de aceitacao ----------
        public static long maxStaleMs = 110;
        /** Minimo de tags usadas no botpose. */
        public static int minTagCount = 1;
        /** Distancia media maxima ate as tags (in). Longe = pose ruidosa. */
        public static double maxTagDistIn = 100;
        /** So mede com robo quase parado (motion blur + latencia). */
        public static double maxRobotSpeedInPerSec = 15;
        public static double maxRobotTurnDegPerSec = 45;
        /** Camera na torreta: torreta tambem precisa estar quase parada. */
        public static double maxTurretSpeedDegPerSec = 60;
        /** Diferenca maxima entre yaw da camera medido e esperado (heading + torreta). */
        public static double maxYawErrorDeg = 10;
        /** Erro de posicao acima disso e suspeito (outlier). */
        public static double maxJumpIn = 8;
        /** Outliers seguidos e coerentes que fazem aceitar (odometria muito derivada). */
        public static int outlierRecoveryCount = 6;
        /** "Coerentes" = cada outlier a menos disso da media dos anteriores (in). */
        public static double outlierConsistencyIn = 3;
        /** Limites do campo no referencial do Pinpoint/Pedro (in). */
        public static double fieldMinIn = 0, fieldMaxIn = 144;

        // ---------- Montagem da camera ----------
        /** true = Limelight presa na TORRETA. false = fixa no chassi. */
        public static boolean cameraOnTurret = true;
        /** Lente em relacao ao EIXO da turret (com turret em 0 graus). Do CAD (09/12/2026): 8,3 cm frente, 3,4 cm esquerda. */
        public static double camFwdIn = 8.3 / 2.54;
        public static double camLeftIn = 0.0;   // centrada na turret (confirmado pelo dev; o CAD dava 3,4 cm)
        /** Yaw da camera em relacao a direcao 0 da torreta. TODO calibrar. */
        public static double camYawOffsetDeg = 0.0;

        // ---------- Referencial ----------
        /**
         * Limelight (FTC: centro do campo, metros) -> Pinpoint/Pedro (canto, polegadas):
         *   pedro = Rot(ftcToPedroRotDeg) * ftc + (fieldCenterIn, fieldCenterIn)
         * CONFIRMAR com X desligado comparando "Pose visao" x "Pose odo".
         */
        public static double ftcToPedroRotDeg = -90.0;
        public static double fieldCenterIn = 72.0;
    }
}