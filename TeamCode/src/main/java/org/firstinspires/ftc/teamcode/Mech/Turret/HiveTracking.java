package org.firstinspires.ftc.teamcode.Mech.Turret;


import com.pedropathing.math.Pose;
import java.util.HashMap;
import java.util.Map;


public class HiveTracking {

    public enum Alliance {RED, BLUE}

    public enum StartPose {


        //CORNER
        RED_RIGHT_UP_CORNER (Alliance.RED, 116, 120, 90),
        RED_RIGHT_DOWN_CORNER (Alliance.RED, 116, 21, 90),
        RED_LEFT_DOWN_CORNER (Alliance.RED, 22, 21, 90),
        RED_LEFT_UP_CORNER (Alliance.RED, 22, 120, 90),

        //=====================================================================

        BLUE_RIGHT_UP_CORNER (Alliance.BLUE, 116, 120, 90),
        BLUE_RIGHT_DOWN_CORNER (Alliance.BLUE, 116, 21, 90),
        BLUE_LEFT_UP_CORNER (Alliance.BLUE, 22, 120, 90),
        BLUE_LEFT_DOWN_CORNER (Alliance.RED, 22, 21, 90),



        //RED
        RED_DOWN(Alliance.RED, 62.0, 8.0, 90.0),
        RED_DOWNAUTO(Alliance.RED, 62.7, 8, 180),
        RED_UP(Alliance.RED, 62.0, 137.5, 90.0),


        //BLUE
        BLUE_DOWN(Alliance.BLUE, 83.0, 8.0, 90.0),
        BLUE_DOWNAUTO(Alliance.BLUE, 82.0, 8.0, 0),
        BLUE_UP(Alliance.BLUE, 86.0, 137.5, 90.0),
        BLUE_UPAUTO(Alliance.BLUE, 79, 133, 0),

        //FOR AUTOPATH TeleOp || Autonomous


        BLUE_PARK(Alliance.BLUE, 130, 45.5, 180),
        BLUE_MIDDLE(Alliance.BLUE, 70.7, 23.5, 0),//DOWN
        RED_PARK(Alliance.RED, 15, 95, 0),
        RED_PARKAUTO(Alliance.RED, 11, 92, 0),
        RED_MIDDLE(Alliance.RED, 70.7, 117.7, 0),//UP


        RED_GARDEN(Alliance.RED, 9.7, 8.48, 180),
        RED_Ushoot(Alliance.RED, 56, 122, -90),
        RED_Dshoot(Alliance.RED, 56, 13, 90),

        //FLOWER
        RED_MIDFflower(Alliance.RED, 22.5, 46.5, 180),
        RED_MIDGflower(Alliance.RED, 12.5, 46.5, 180),
        RED_MIDGflowerAUTO(Alliance.RED, 7, 46.5, 180),
        RED_UPFflower (Alliance.RED, 46.7, 118.5, 90),
        RED_UPGflower (Alliance.RED, 46.7, 132, 90),
        RED_UPGflowerAUTO (Alliance.RED, 46.7, 136.2, 90),

        //==========================================

        BLUE_GARDEN(Alliance.BLUE, 133, 133, 0),
        BLUE_Ushoot(Alliance.BLUE, 83, 122, -90),
        BLUE_Dshoot(Alliance.BLUE, 83, 13, 90),

        //FLOWER
        BLUE_MIDFflower (Alliance.BLUE, 118.7, 94.7, 0),
        BLUE_MIDGflower (Alliance.BLUE, 128, 94.7, 0),
        BLUE_DWNFflower (Alliance.BLUE, 94.5, 22.7, -90),
        BLUE_DWNFflowerAUTO (Alliance.BLUE, 92, 22.7, -90),
        BLUE_DWNGflower (Alliance.BLUE, 94.5, 9.2, -90),
        BLUE_MIDGflowerAUTO (Alliance.BLUE, 130.5, 94.7, 0), // shortcut: espelhado do RED (G + 2.5 in), medir



        /*EXTRA

        Four arena local's to verify if the robot rlly score's(a tip btw)
        >>With Limelight<<
        */
        RED_LLdown (Alliance.RED, 22.7, 23, -90),
        RED_LLup   (Alliance.RED, 22.7, 118.7, 90),
        BLUE_LLup  (Alliance.BLUE, 118.7,118.7, -90),
        BLUE_LLdown(Alliance.BLUE, 118.7, 23, 90);


        public final Alliance alliance;
        public final double x, y, headingDeg;

        StartPose(Alliance alliance, double x, double y, double headingDeg) {
            this.alliance = alliance;
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
        }

        // Pose para passar no pimpas.setPose(...). O heading vai em radianos.
        public Pose toPose() {
            return new Pose(x, y, Math.toRadians(headingDeg));
        }
    }

    // ---------- Hives (X, Y) = PONTO DE MIRA (nao a posicao das tags) ----------
    // Confirmado: a boca fica ~3 in a frente do painel das tags (por isso Y difere do TAG_POS).
    private static final double RED_DOWN_X = 58.0, RED_DOWN_Y = 56.5;   // x = meio das tags 35 (55.4) e 36 (60.6)
    private static final double RED_UP_X = 58.0, RED_UP_Y = 82.0;
    private static final double BLUE_DOWN_X = 84.0, BLUE_DOWN_Y = 59.0;
    private static final double BLUE_UP_X = 84.0, BLUE_UP_Y = 84.0;

    // ---------- IDs das AprilTags ----------
    public static final int[] RED_DOWN_TAGS = {34, 35, 36, 37};
    public static final int[] RED_UP_TAGS = {30, 31, 32, 33};
    public static final int[] BLUE_DOWN_TAGS = {38, 39, 40, 41};
    public static final int[] BLUE_UP_TAGS = {42, 43, 44, 45};

    // ---------- Posicao (X, Y) de cada AprilTag no campo ----------
    // Mesmo sistema de coordenadas das hives/Pinpoint (polegadas). Medir o CENTRO de cada tag.
    // Cada tag fica num ponto diferente da hive, entao o tx dela NAO aponta para o centro
    // da hive -> sem isso, ver a tag da esquerda puxa a mira para a esquerda e vice-versa.
    // Enquanto estiver NaN, a tag e comparada com o centro da hive (comportamento antigo).
    private static final Map<Integer, double[]> TAG_POS = new HashMap<>();
    // TEM que ficar ANTES do static {} abaixo: o Java roda na ordem do arquivo. Declarado
    // depois, o mapa ainda era null quando o bloco rodava -> erro ao carregar a classe ->
    // o app do Robot Controller caia (Driver Hub desconectava ao dar play).
    private static final Map<Integer, Double> TAG_Z_IN = new HashMap<>();

    static {
        // Medido com a Limelight (Tag Size 80,3 mm). Y = face das tags; X centralizado
        // na hive (tags simetricas na boca), mantendo o espacamento medido.
        // Mesmos valores do Limelight/hives_vermelhas.fmap -> mudar os dois juntos.
        //
        // CORRIGIDO (10/12/2026): as tags 30-33 estavam em y = 83.7, mas o .fmap da Limelight
        // tem y = 78.9 (ftc x = -0.1753 m). Os dois paineis ficam 78.9 - 60 = 18.8 in um do
        // outro = distancia entre as CELLS no manual (TU12, 9.6.2). Com 83.7 dava 23.7 in:
        // a mira da hive UP saia torta. As azuis UP (42-45) tinham o mesmo erro.
        // Altura (z) de cada tag tambem vem do .fmap: 30-33 = 1.10 m, 34-37 = 1.13 m.
        //
        // RED_UP (face aponta para +y) - IDs 30-33
        tag(30, 64.3, 78.9, 1.10);
        tag(31, 60.8, 78.9, 1.10);
        tag(32, 55.2, 78.9, 1.10);
        tag(33, 51.7, 78.9, 1.10);
        // RED_DOWN (face aponta para -y) - IDs 34-37 (confirmado na Limelight 09/12/2026)
        tag(34, 51.5, 60, 1.13);
        tag(35, 55.4, 60, 1.13);
        tag(36, 60.6, 60, 1.13);
        tag(37, 64.5, 60, 1.13);
        // BLUE_DOWN - alturas copiadas do vermelho (CONFERIR no campo)
        tag(38, 77.5, 60, 1.13);
        tag(39, 81.1, 60, 1.13);
        tag(40, 86.3, 60, 1.13);
        tag(41, 90.4, 60, 1.13);
        // BLUE_UP
        tag(42, 90.2, 78.9, 1.10);
        tag(43, 86.7, 78.9, 1.10);
        tag(44, 81.1, 78.9, 1.10);
        tag(45, 77.5, 78.9, 1.10);
    }

    private static void tag(int id, double x, double y, double zMeters) {
        TAG_POS.put(id, new double[]{x, y});
        TAG_Z_IN.put(id, zMeters * 39.3701);
    }

    /** Altura (in) do centro da tag acima do chao, do .fmap. NaN se desconhecida. */
    public static double getTagHeightIn(int id) {
        Double z = TAG_Z_IN.get(id);
        return z == null ? Double.NaN : z;
    }

    /** Posicao (x, y) da tag no campo, ou null. */
    public static double[] getTagPosition(int id) {
        return hasTagPosition(id) ? TAG_POS.get(id) : null;
    }

    /**
     * true se a posicao da tag ja foi preenchida em TAG_POS.
     */
    public static boolean hasTagPosition(int id) {
        double[] p = TAG_POS.get(id);
        return p != null && !Double.isNaN(p[0]) && !Double.isNaN(p[1]);
    }

    /**
     * Ponto (x, y) no campo que a tag representa: a posicao medida da tag, ou o centro
     * da hive atual se a tag ainda nao foi medida.
     */
    public double[] tagPointOrHive(int id) {
        if (hasTagPosition(id)) return TAG_POS.get(id);
        return new double[]{getHiveX(), getHiveY()};
    }

    // ---------- Ajustes ----------
    /**
     * Folga (polegadas) em volta da linha divisória, evita ficar trocando de lado.
     */
    private static final double HYSTERESIS_IN = 4.0;

    /**
     * Onde a turret aponta quando o motor está em 0° (0 = para a frente do robô).
     */
    private static final double TURRET_ZERO_OFFSET_DEG = 0.0;

    /**
     * Posição do EIXO de giro da turret em relação ao centro do robô (polegadas).
     * X = para a FRENTE (+) / tras (-), Y = para a ESQUERDA (+) / direita (-).
     * "Centro do robô" = o mesmo ponto usado nos pod offsets do PinpointConf.
     * Com 0 aqui e a turret fora do centro, a mira erra de um jeito que muda com a
     * posicao e o heading do robo.
     * Medido: eixo 24,8 cm para a FRENTE do centro, alinhado no centro na lateral.
     * (public: o VisionPoseCorrector usa para ir da camera ao centro do robo)
     */
    public static final double TURRET_OFFSET_X_IN = 24.8 / 2.54;  // 24,8 cm = 9,76 in
    public static final double TURRET_OFFSET_Y_IN = 0.0;

    private final Alliance alliance;
    private final double hiveUpX, hiveUpY, hiveDownX, hiveDownY;
    private final double divisorY;
    private boolean sideUp;

    // Robo no lado X da outra alianca (vermelho: x > 72; azul: x < 72)
    private static final double FIELD_CENTER_X = 72.0;
    private static final double OPPOSITE_HYSTERESIS_IN = 2.0;
    private boolean oppositeSide;

    public HiveTracking(StartPose start) {
        this(start.toPose(), start.alliance);
    }
    public HiveTracking(Pose pose, Alliance alliance1){
        this.alliance = alliance1;

        if (alliance1 == Alliance.RED){
            hiveUpX = RED_UP_X;
            hiveUpY = RED_UP_Y;
            hiveDownX = RED_DOWN_X;
            hiveDownY = RED_DOWN_Y;
        }
        else{
            hiveUpX = BLUE_UP_X;
            hiveUpY = BLUE_UP_Y;
            hiveDownX = BLUE_DOWN_X;
            hiveDownY = BLUE_DOWN_Y;
        }

        divisorY = (hiveUpY + hiveDownY) / 2.0;
        sideUp = pose.y() > divisorY;
        oppositeSide = intoOppositeSide(pose.x()) > 0;
    }

    /** > 0 = polegadas para dentro do lado da outra alianca. */
    private double intoOppositeSide(double x) {
        return alliance == Alliance.RED ? x - FIELD_CENTER_X : FIELD_CENTER_X - x;
    }



    /**
     * Chame todo loop com a posição do Pinpoint. Retorna o SideToTrack (true = cima).
     */
    public boolean update(double x, double y) {
        if (sideUp) {
            if (y < divisorY - HYSTERESIS_IN) sideUp = false;
        } else {
            if (y > divisorY + HYSTERESIS_IN) sideUp = true;
        }
        double d = intoOppositeSide(x);
        if (oppositeSide) {
            if (d < -OPPOSITE_HYSTERESIS_IN) oppositeSide = false;
        } else {
            if (d > OPPOSITE_HYSTERESIS_IN) oppositeSide = true;
        }
        return sideUp;
    }

    public boolean isOppositeSide() {
        return oppositeSide;
    }

    /**
     * Graus extras na mira com o robo no lado da outra alianca: soma no sentido em que a
     * mira ja desvia da frente da hive (embaixo a frente e +y, em cima -y). Fora disso, 0.
     */
    public double extraAimDeg(double x, double y, double headingFieldDeg) {
        if (!oppositeSide) return 0;
        double[] axis = turretAxis(x, y, headingFieldDeg);
        double bearing = Math.toDegrees(Math.atan2(getHiveY() - axis[1], getHiveX() - axis[0]));
        double desvio = normalize180(bearing - (sideUp ? -90.0 : 90.0));
        return Math.signum(desvio) * TurretConfig.oppositeSideExtraDeg;
    }

    public boolean isSideUp() {
        return sideUp;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public double getHiveX() {
        return sideUp ? hiveUpX : hiveDownX;
    }

    public double getHiveY() {
        return sideUp ? hiveUpY : hiveDownY;
    }

    /**
     * IDs das AprilTags da hive que está sendo rastreada agora.
     */
    public int[] getTagIds() {
        if (alliance == Alliance.RED) return sideUp ? RED_UP_TAGS : RED_DOWN_TAGS;
        return sideUp ? BLUE_UP_TAGS : BLUE_DOWN_TAGS;
    }

    /** Tags do MEIO de cada hive (31/32, 35/36, 39/40, 43/44): a turret mira entre elas. */
    public static boolean isMiddleTag(int id) {
        for (int[] t : new int[][]{RED_UP_TAGS, RED_DOWN_TAGS, BLUE_DOWN_TAGS, BLUE_UP_TAGS})
            if (id == t[1] || id == t[2]) return true;
        return false;
    }

    /** Ponto do MEIO das 2 tags centrais da hive rastreada (ex.: entre 35 e 36). */
    public double[] getMiddlePoint() {
        int[] t = getTagIds();
        if (t.length >= 3 && hasTagPosition(t[1]) && hasTagPosition(t[2])) {
            double[] a = TAG_POS.get(t[1]), b = TAG_POS.get(t[2]);
            return new double[]{(a[0] + b[0]) / 2, (a[1] + b[1]) / 2};
        }
        return new double[]{getHiveX(), getHiveY()};
    }

    public boolean isTrackedTag(int id) {
        for (int t : getTagIds()) if (t == id) return true;
        return false;
    }

    /**
     * Posicao (x, y) do EIXO da turret no campo, a partir da pose do robo.
     */
    public static double[] turretAxis(double x, double y, double headingFieldDeg) {
        double h = Math.toRadians(headingFieldDeg);
        return new double[]{
                x + TURRET_OFFSET_X_IN * Math.cos(h) - TURRET_OFFSET_Y_IN * Math.sin(h),
                y + TURRET_OFFSET_X_IN * Math.sin(h) + TURRET_OFFSET_Y_IN * Math.cos(h)
        };
    }

    /**
     * Ângulo (graus) que a turret deve ter para apontar para a hive atual,
     * usando só a odometria. 0 = frente do robô, anti-horário positivo.
     */
    public double turretAngleDeg(double x, double y, double headingFieldDeg) {
        return turretAngleToPointDeg(getHiveX(), getHiveY(), x, y, headingFieldDeg);
    }

    /**
     * Ângulo (graus) da turret para apontar para uma AprilTag especifica.
     * Se a posicao da tag nao foi preenchida, retorna o angulo para o centro da hive.
     */
    public double turretAngleToTagDeg(int id, double x, double y, double headingFieldDeg) {
        if (!hasTagPosition(id)) return turretAngleDeg(x, y, headingFieldDeg);
        double[] p = TAG_POS.get(id);
        return turretAngleToPointDeg(p[0], p[1], x, y, headingFieldDeg);
    }

    private double turretAngleToPointDeg(double px, double py,
                                         double x, double y, double headingFieldDeg) {
        double[] axis = turretAxis(x, y, headingFieldDeg);
        double paraPonto = Math.toDegrees(Math.atan2(py - axis[1], px - axis[0]));
        return normalize180(paraPonto - headingFieldDeg - TURRET_ZERO_OFFSET_DEG);
    }

    /**
     * Distância (polegadas) do CENTRO do robô até a hive atual.
     */
    public double distanceToHive(double x, double y) {
        return Math.hypot(getHiveX() - x, getHiveY() - y);
    }

    /**
     * Distância (polegadas) do EIXO DA TURRET até a hive atual. Use esta para o shooter.
     */
    public double distanceFromTurretToHive(double x, double y, double headingFieldDeg) {
        double[] axis = turretAxis(x, y, headingFieldDeg);
        return Math.hypot(getHiveX() - axis[0], getHiveY() - axis[1]);
    }

    private static double normalize180(double deg) {
        return ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}