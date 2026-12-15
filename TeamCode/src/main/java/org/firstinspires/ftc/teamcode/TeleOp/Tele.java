package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Autonomous.pedro.AutoPathTeleOp;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.Constants;
import org.firstinspires.ftc.teamcode.Mech.Color_Sensor;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.MainMech.FieldCentric;
import org.firstinspires.ftc.teamcode.Mech.MainMech.LimeLight;
import org.firstinspires.ftc.teamcode.Mech.Led.RGB_Indicator;
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Servos.GateServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodAim;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.LeftRampServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.RightRampServo;
import org.firstinspires.ftc.teamcode.Mech.StoragePosition;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;
import org.firstinspires.ftc.teamcode.Mech.ValuesToShoot;
import org.firstinspires.ftc.teamcode.Mech.Turret.CameraAutoCal;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretConfig;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretController;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.VisionPoseCorrector;

@Disabled
@TeleOp(name = "TeleOp", group = "TeleOp")
public class Tele extends LinearOpMode {

    //INSTANCE
    // Sem autonomo antes: comeca daqui
    private static final Pose DEFAULT_START = HiveTracking.StartPose.RED_DOWN.toPose();
    private static final double DEFAULT_TURRET_DEG = -180; // comeca enrolada



    Follower follower;


    //TURRET
    TurretController turret;
    TurretTracking tracker;





    VoltageSensor volt;
    Feeder   feeder = new Feeder();
    MidTake  midTake= new MidTake();
    GateServo gateServo = new GateServo();
    HoodServo hood = new HoodServo();
    HoodAim hoodAim = new HoodAim();
    CameraAutoCal camCal = new CameraAutoCal();
    RightRampServo Rightramp  = new RightRampServo();
    LeftRampServo Leftramp   = new LeftRampServo();
    AutoPathTeleOp autoPathTeleOp;
    TurnOn_TurnOff button = new TurnOn_TurnOff();
    RGB_Indicator indicator = new RGB_Indicator();
    Color_Sensor sensor = new Color_Sensor();
    LimeLight limeLight = new LimeLight();
    VisionPoseCorrector vision;
    HiveTracking hive;
    Shooter shooter;
    double InitialshooterVel = 1295;   // ultimo valor valido da tabela
    double shooterTrim = -50;          // -50 em cima da tabela (+200 forte demais, -300 fraco demais); dpad cima/baixo do gamepad1 ajusta daqui
    // Velocidade do midTake / velocidade do shooter. Mesma corrente, mesma engrenagem e mesmo motor = 1.0.
    // Se as engrenagens/motores forem diferentes: (ticks/s do midTake) / (ticks/s do shooter) medidos girando juntos.
    static final double MIDTAKE_RATIO = 1.0;
    // P do PID de velocidade do midTake (era 2). Se o conjunto oscilar/zumbir, descer para 15.
    static final double MIDTAKE_P = 30;
    // Feeder: volta a empurrar quando o shooter esta a menos de FEED_READY_TOL do alvo (ticks/s)
    // e para quando cai mais que FEED_STOP_DROP. Bolas saindo fracas -> diminuir FEED_READY_TOL.
    static final double FEED_READY_TOL = 60;
    static final double FEED_STOP_DROP = 120;
    static final double FEED_STABLE_RISE = 5;      // subiu menos que isso no loop = estabilizou
    static final double FEED_MAX_WAIT_MS = 500;    // espera maxima: depois disso libera de qualquer jeito
    boolean shooterPronto = false;
    double velLiberou = 0, lastVelReal = 0;
    ElapsedTime esperaFeed = new ElapsedTime();
    ElapsedTime estavelTimer = new ElapsedTime();


    ElapsedTime gateTime = new ElapsedTime();
    //BUTTON'S

    boolean lastLB = false, FLOWER_DOWN = false;
    boolean lastReset = false;
    boolean lastHold = false, Hold = false;
    boolean lastMode = false, Mode = false;
    boolean lastRT = false, RT_ON = false;
    boolean lastTrack = false, Track = false;
    boolean lastDown = false, lastUp = false;

    double lastRaw = 0, headingUnwrapped = 0;

    //====================================

    double holdX;
    double holdY;
    Pose holdPos;

    int Quant = 0;


    @Override
    public void runOpMode(){

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }



        //INIT

        // Alianca vem do autonomo; sem autonomo o piloto escolhe no init (X = azul, B = vermelho)
        HiveTracking.Alliance alliance = StoragePosition.alliance != null
                ? StoragePosition.alliance : HiveTracking.Alliance.RED;

        turret = new TurretController(hardwareMap.get(DcMotorEx.class, "turret"));
        turret.setAngle(StoragePosition.turretDeg != null ? StoragePosition.turretDeg : DEFAULT_TURRET_DEG);
        volt = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;
        tracker = new TurretTracking(turret);

        feeder.init(hardwareMap);
        Rightramp.init(hardwareMap);
        Leftramp.init(hardwareMap);
        shooter = new Shooter(volt);
        shooter.init(hardwareMap);
        midTake.init(hardwareMap);
        gateServo.init(hardwareMap);
        hood.init(hardwareMap);


        follower = Constants.create(hardwareMap);

        vision = new VisionPoseCorrector((PinpointLocalizer) follower.localizer);
        limeLight.init(hardwareMap);

        autoPathTeleOp = new AutoPathTeleOp(follower);
        FieldCentric fieldCentric = new FieldCentric(follower);
        // frente do piloto = heading da largada (90 graus), nao para onde o robo terminou o autonomo
        fieldCentric.setForward(DEFAULT_START.heading());

        indicator.init(hardwareMap);
        indicator.setColorBasedInNumber(0);
        sensor.init(hardwareMap, 0.5f);


        gateServo.ShooterIsWorking(false);

        // Init: sem autonomo, escolhe a alianca no gamepad1
        while (opModeInInit()) {
            if (StoragePosition.alliance == null) {
                if (gamepad1.x) alliance = HiveTracking.Alliance.BLUE;
                if (gamepad1.b) alliance = HiveTracking.Alliance.RED;
            }
            telemetry.addData("Alianca", "%s (%s)", alliance,
                    StoragePosition.alliance != null ? "do AUTONOMO" : "X = azul, B = vermelho");
            telemetry.addData("Pose inicial", StoragePosition.LastPose != null
                    ? "AUTONOMO" : "PADRAO (robo na largada DOWN da alianca)");
            telemetry.addData("Turret inicial", "%.1f", turret.angleDeg);
            telemetry.update();
        }

        boolean red = alliance == HiveTracking.Alliance.RED;
        Pose start = StoragePosition.LastPose != null ? StoragePosition.LastPose
                : (red ? HiveTracking.StartPose.RED_DOWN : HiveTracking.StartPose.BLUE_DOWN).toPose();
        follower.setPose(start);
        follower.manual(0,0,0);
        follower.update();
        hive = new HiveTracking(start, alliance);
        limeLight.TurnON(red, hive.isSideUp());
        lastRaw = Math.toDegrees(follower.pose().heading());
        vision.reset();
        // Turret ja comeca procurando a hive no start (gamepad2 A desliga/liga)
        Track = true;
        tracker.reset();
        while(opModeIsActive()){


            double x  = -gamepad1.left_stick_x;
            double y  = -gamepad1.left_stick_y;
            double rx = -gamepad1.right_stick_x;
            Pose pose =  follower.pose();


            // TURN ON/OFF

            FLOWER_DOWN = button.IsActivate(gamepad1.left_bumper, lastLB, FLOWER_DOWN);
            lastLB = gamepad1.left_bumper;

            Mode  = button.IsActivate(gamepad1.b, lastMode, Mode);
            lastMode = gamepad1.b;

            boolean wasHold = Hold;
            Hold  = button.IsActivate(gamepad1.back, lastHold, Hold);
            if (wasHold && !Hold) follower.manual(0,0,0); // desligou o Hold: larga o path de volta

            if (RT_ON && gamepad1.right_trigger > 0.5) sensor.ResetBallCounter();


            RT_ON = button.IsActivate(gamepad1.right_trigger > 0.5, lastRT, RT_ON);


            if (gamepad1.right_trigger > 0.5 && !lastRT) gateTime.reset();

            lastRT = gamepad1.right_trigger > 0.5;


            boolean reset = gamepad1.options && !lastReset;
            lastReset = gamepad1.options;


            if (gamepad1.back && !lastHold){
                holdPos = pose;
                holdX   = Math.round(pose.x());
                holdY   = Math.round(pose.y());
            } lastHold  = gamepad1.back;


            boolean moved = Math.abs(x) > 0.1 || Math.abs(y) > 0.1 || Math.abs(rx) > 0.1;
            boolean PosPressed = gamepad1.dpad_left || gamepad1.dpad_right
                    || gamepad1.dpad_down || gamepad1.dpad_up;



            if (moved){
                DrivePowers p = Mode ? fieldCentric.powers(x, y, rx) : new DrivePowers(y, x, rx);
                follower.manual(p);
            }
            else if (Hold && holdPos != null) autoPathTeleOp.HoldPosition(follower, holdPos, holdX, holdY, pose.x(), pose.y());

            else if (!PosPressed && !follower.following()) follower.manual(0,0,0);

            else autoPathTeleOp.GoToPosition(gamepad2.dpad_left && red, gamepad2.dpad_left && !red, // park da alianca
                        gamepad2.dpad_down, gamepad2.dpad_up,
                        false, false, false, false );

            if (reset) fieldCentric.resetHeading();




            follower.update();

            Pose cur = follower.pose();
            double fx = cur.x(), fy = cur.y(), raw = Math.toDegrees(cur.heading());

            // heading sem salto de +-180 para o feedforward da turret
            double d = raw - lastRaw;
            if (d > 180) d -= 360;
            if (d < -180) d += 360;
            headingUnwrapped += d;
            lastRaw = raw;

            // Limelight corrige a pose do Pinpoint (X segurado aplica; solto so mede)
            limeLight.setSide(red, hive.isSideUp());
            LLResult ll = limeLight.getResult();
            // A LIMELIGHT ACERTA A POSE DOS PODS (depois de ver as tags 7 s sem parar, contado no
            // tracker). Depois disso turret, hood e shooter seguem SO a pose dos pods.
            boolean llCorrige = Track && tracker.isVisionWindowOpen();
            if (vision.update(ll, fx, fy, raw, turret.angleDeg, turret.velDegPerSec, llCorrige)) {
                fx = vision.getCorrectedX();
                fy = vision.getCorrectedY();
                raw = vision.getCorrectedHeadingDeg();
                lastRaw = raw;
                tracker.onPoseCorrected(); // senao a correcao conta duas vezes (pose + bias)
            }
            hive.update(fx, fy);

            // FEEDER: com o shooter ligado, so empurra a proxima bola quando o shooter RECUPEROU a
            // velocidade (cada bola derruba a velocidade; sem isso a 2a/3a saiam mais fracas).
            // shooterPronto vem do loop anterior (atualizado la embaixo, junto do shooter).
            boolean querAlimentar = gamepad1.right_bumper || gamepad2.right_bumper;
            feeder.activate(gamepad1.y || gamepad2.left_bumper,
                    querAlimentar && (!RT_ON || shooterPronto));

            // TURRET: gamepad2 A liga/desliga o tracking; desligado = gatilhos do gamepad2
            Track = button.IsActivate(gamepad2.a, lastTrack, Track);
            if (Track && gamepad2.a && !lastTrack) tracker.reset(); // so na borda que liga
            lastTrack = gamepad2.a;

            double v = volt != null ? volt.getVoltage() : 12.0;
            if (Track) {
                turret.enabled = true;
                tracker.updateHeading(headingUnwrapped);
                tracker.update(ll, hive, fx, fy, raw);
                turret.update(tracker.getTargetVelocity(), v);
            } else {
                turret.enabled = false;
                double direita = gamepad1.dpad_right ? 0.5 : 0;
                double esquerda = gamepad2.dpad_left ? 0.5 : 0;
                turret.manualPower =  direita - esquerda;
                turret.update(0, v);
            }


            // HOOD + SHOOTER juntos: mesma distancia, pela pose dos pods.
            // Hood por trigonometria, shooter pela tabela ValuesToShoot; os dois mudam suave.
            double distHive = hive.distanceFromTurretToHive(fx, fy, raw);
            // Distancia para HOOD + SHOOTER pela pose dos PODS (que a Limelight mantem certa).
            double hoodPos = feeder.getHoodPos();
            // distancia pela TAG (Limelight) -> velocidade do shooter e hood; sem tag, pelos pods
            double hoodAlvo = hoodAim.update(ll, hive, raw, turret.angleDeg, distHive, hoodPos);
            // SEM ENCODER: hood pela posicao estimada do proprio servo (tempo de giro).
            // Mais longe -> levanta; mais perto -> abaixa.
            double hoodFrac = hoodAim.getHoodFraction();
            hood.goToFraction(hoodFrac);

            double vel = hoodAim.getShooterVel();
            if (!Double.isNaN(vel)) InitialshooterVel = vel;   // NaN na tabela = segura o ultimo

            // dpad do gamepad1: ajuste fino somado em cima da tabela (antes a tabela apagava o ajuste)
            if (gamepad1.dpad_down && !lastDown) shooterTrim -= 20;
            if (gamepad1.dpad_up && !lastUp) shooterTrim += 20;
            lastDown = gamepad1.dpad_down;
            lastUp = gamepad1.dpad_up;
            double shooterVel = InitialshooterVel + shooterTrim;

            // Shooter e MidTake estao na MESMA corrente: os dois tem que pedir a mesma velocidade
            // (x relacao da corrente). Antes o midTake pedia +50 e ficava brigando com o shooter.
            // P do midTake subiu de 2 para MIDTAKE_P: na mesma corrente ele AJUDA o shooter a
            // recuperar depois de cada bola (antes so o shooter fazia forca). Os dois com bateria compensada.
            shooter.Activate(RT_ON, shooterVel);
            midTake.Activate(RT_ON, MIDTAKE_P, 15.5, 0, 0, shooterVel * MIDTAKE_RATIO);

            // Pronto para a proxima bola: com histerese (volta a alimentar perto do alvo,
            // para so quando cai bastante: nao fica liga/desliga)
            double velReal = shooter.getVelocity();
            // Pronto = perto do alvo OU a velocidade parou de subir (o shooter pode estabilizar um
            // pouco abaixo do alvo) OU esperou demais. Nunca trava o feeder.
            // Deixa de estar pronto quando cai FEED_STOP_DROP abaixo da velocidade em que liberou.
            if (!RT_ON) {
                shooterPronto = false;
                esperaFeed.reset();
            } else if (shooterPronto) {
                if (velReal < velLiberou - FEED_STOP_DROP) {
                    shooterPronto = false;
                    esperaFeed.reset();
                }
            } else {
                // estavel = ficou 150 ms SEGUIDOS sem subir (uma leitura repetida do encoder nao basta)
                if (velReal - lastVelReal >= FEED_STABLE_RISE || velReal < shooterVel * 0.7) estavelTimer.reset();
                boolean estavel = estavelTimer.milliseconds() > 150;
                if (velReal > shooterVel - FEED_READY_TOL
                        || estavel
                        || esperaFeed.milliseconds() > FEED_MAX_WAIT_MS) {
                    shooterPronto = true;
                    velLiberou = velReal;
                }
            }
            lastVelReal = velReal;
            //midTake.runWithout(RT_ON, 0.8f);

            gateServo.ShooterIsWorking(RT_ON && gateTime.milliseconds() > 800);

            //BALL's COUNTER


            Quant = sensor.CountBall(false, 35, 75, 2);
            if (gamepad1.left_stick_button || gamepad2.back) sensor.ResetBallCounter();

            //COLOR BASED IN BALL's COUNTER

            indicator.setColorBasedInNumber(Quant);


            //FLOWER SERVO
            Flower();



            // ---- Telemetria: so o essencial ----
            telemetry.addData("Turret", "%s  %.0f/%.0f graus%s",
                    Track ? tracker.state : "MANUAL (g2 A)", turret.getTarget(), turret.angleDeg,
                    turret.isUnwinding() ? "  DANDO A VOLTA" : tracker.isBuscando() ? "  PROCURANDO TAG" : "");
            telemetry.addData("Erro camera (35/36)", "%.1f graus  (tem que ir para ~0)",
                    tracker.getCamCenterErrDeg());
            telemetry.addData("Shooter", "%.0f/%.0f  %s  (ajuste %+.0f)",
                    InitialshooterVel + shooterTrim, velReal, shooterPronto ? "PRONTO" : "...", shooterTrim);
            telemetry.addData("Hood", "%s  alvo %.0f%%  agora %.0f%%  pot %.2f",
                    hood.getOpenLoopStatus(), hoodFrac * 100, hood.getEstimatedFraction() * 100, hood.getPower());
            telemetry.addData("Distancia", "%.0f in (%s)", hoodAim.getDistance(), hoodAim.getFonte());
            telemetry.addData("Bateria", "%.1f V", shooter.getBatteryVolts());
            telemetry.addData("Mira", tracker.getVisionStatus());
            telemetry.update();



        }
        limeLight.TurnOFF();
        turret.enabled = false;
        turret.manualPower = 0;
        turret.update(0, volt != null ? volt.getVoltage() : 12.0);
        // So Init+Stop (sem Start): nada se mexeu, mantem o que o autonomo salvou.
        // Partida rodou: pose velha nao serve (robo e carregado), mas a turret continua onde parou.
        if (isStarted()) {
            StoragePosition.LastPose = null;
            StoragePosition.alliance = null;
        }
        StoragePosition.turretDeg = turret.angleDeg;
        Leftramp.Position(false);
        Rightramp.Position(false);
        gateServo.ShooterIsWorking(false);
        hood.stop();
    }
    private void Flower(){
        Rightramp.Position(FLOWER_DOWN);
        Leftramp.Position(FLOWER_DOWN);
    }
}
