package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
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
import org.firstinspires.ftc.teamcode.Mech.LogRow;
import org.firstinspires.ftc.teamcode.Mech.MatchLogger;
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
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretController;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.VisionPoseCorrector;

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
    RightRampServo Rightramp  = new RightRampServo();
    LeftRampServo Leftramp   = new LeftRampServo();
    AutoPathTeleOp autoPathTeleOp;
    TurnOn_TurnOff button = new TurnOn_TurnOff();
    RGB_Indicator indicator = new RGB_Indicator();
    Color_Sensor sensor = new Color_Sensor();
    LimeLight limeLight = new LimeLight();
    VisionPoseCorrector vision;
    MatchLogger log = new MatchLogger();   // CSV para replay/replay.html
    HiveTracking hive;
    Shooter shooter;
    double InitialshooterVel = 10;
    double compensador = 0;// ultimo valor valido da tabela


    ElapsedTime gateTime = new ElapsedTime();
    boolean noAlvo = false;   // shooter chegou no alvo neste tiro
    //BUTTON'S

    boolean lastLB = false, FLOWER_DOWN = false;
    boolean lastReset = false;
    boolean lastHold = false, Hold = false;
    boolean lastMode = false, Mode = false;
    boolean lastRT = false, RT_ON = false;
    boolean lastTrack = false, Track = true;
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
                : (red ? HiveTracking.StartPose.RED_DOWNTELE : HiveTracking.StartPose.BLUE_DOWNTELE).toPose();
        follower.setPose(start);
        follower.manual(0,0,0);
        follower.update();
        hive = new HiveTracking(start, alliance);
        limeLight.TurnON(red, hive.isSideUp());
        lastRaw = Math.toDegrees(follower.pose().heading());
        vision.reset();
        log.open("tele");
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
            if (vision.update(ll, fx, fy, raw, turret.angleDeg, turret.velDegPerSec, gamepad1.x)) {
                fx = vision.getCorrectedX();
                fy = vision.getCorrectedY();
                raw = vision.getCorrectedHeadingDeg();
                lastRaw = raw;
                tracker.onPoseCorrected(); // senao a correcao conta duas vezes (pose + bias)
            }
            hive.update(fx, fy);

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


            // Shooter pela distancia horizontal (odometria) ate a hive; NaN na tabela = segura o ultimo
            double distHive = hive.distanceFromTurretToHive(fx, fy, raw);
            hoodAim.update(ll, hive, distHive);
            // Shooter ligado: hood forca para baixo; desligado: segue a mira pela distancia
            if (RT_ON) hood.forceDown();
            else hood.goToFraction(hoodAim.getHoodFraction());
            double vel = ValuesToShoot.motorPower(distHive, hive.getAlliance());
            if (!Double.isNaN(vel)) InitialshooterVel = vel;

            // dpad ^ v: soma/tira 50 ticks/s do alvo do shooter
            if (gamepad1.dpad_up && !lastUp) compensador += 50;
            if (gamepad1.dpad_down && !lastDown) compensador -= 50;
            lastDown = gamepad1.dpad_down;
            lastUp = gamepad1.dpad_up;

            double alvoRpm = Math.max(0, InitialshooterVel) + compensador;
            shooter.Activate(RT_ON, alvoRpm );
            midTake.run(RT_ON);


            // Feeder: RB empurra, Y/LB volta bola (sem trava de estabilizacao)
            feeder.activate(gamepad1.y || gamepad2.left_bumper,
                    gamepad1.right_bumper || gamepad2.right_bumper);



            // gate so com o shooter no alvo (tra va aberto ate desligar); 3 s = abre mesmo assim
            if (!RT_ON) noAlvo = false;
            else if (shooter.atSpeed(alvoRpm, 60)) noAlvo = true;
            boolean gateAberto = RT_ON && (noAlvo || gateTime.milliseconds() > 3000);
            gateServo.ShooterIsWorking(gateAberto);

            //BALL's COUNTER


            Quant = sensor.CountBall(false, 35, 75, 2);
            if (gamepad1.left_stick_button || gamepad2.back) sensor.ResetBallCounter();

            //COLOR BASED IN BALL's COUNTER

            indicator.setColorBasedInNumber(Quant);


            //FLOWER SERVO
            Flower();



            // LOG: uma linha por loop (odo = Pinpoint antes da Limelight; pose = depois da correcao)
            LogRow.put(log, cur, fx, fy, raw, vision, turret, tracker, Track, shooter, alvoRpm, distHive,
                    hoodAim.getHoodFraction(), v, RT_ON, gateAberto, red);
            log.put("hold", Hold);
            log.put("fieldcentric", Mode);
            log.put("bolas", Quant);
            log.commit();

            telemetry.addData("Mode", Mode ? "FieldCentric" : "Normal");
            telemetry.addData("Holding", Hold);
            telemetry.addLine("====================================");
            telemetry.addData("Tracking (g2 A)", Track ? tracker.state : "OFF");
            telemetry.addLine("================================================");
            // Shooting em rpm
            double velShRpm = Math.abs(shooter.getVelocityRpm());
            double alvoShRpm = Shooter.ticksToRpm(alvoRpm);
            telemetry.addData("Shooter", RT_ON ? "LIGADO" : "desligado");
            telemetry.addData("Alvo", "%.0f rpm (tabela %.0f %+.0f dpad, ticks/s)", alvoShRpm, InitialshooterVel, compensador);
            telemetry.addData("Vel", "%.0f rpm", velShRpm);
            telemetry.addData("Erro", "%.0f rpm", alvoShRpm - velShRpm);
            telemetry.update();



        }
        log.close();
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
