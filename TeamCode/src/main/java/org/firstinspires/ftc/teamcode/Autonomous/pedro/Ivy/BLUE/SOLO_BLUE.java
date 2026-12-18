package org.firstinspires.ftc.teamcode.Autonomous.pedro.Ivy.BLUE;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.limelightvision.LLResult;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.AutoPathAuto;
import org.firstinspires.ftc.teamcode.Mech.Servos.LeftRampServo;
import org.firstinspires.ftc.teamcode.Mech.LogRow;
import org.firstinspires.ftc.teamcode.Mech.MatchLogger;
import org.firstinspires.ftc.teamcode.Mech.StoragePosition;
import org.firstinspires.ftc.teamcode.Mech.ValuesToShoot;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.Constants;
import org.firstinspires.ftc.teamcode.Mech.Color_Sensor;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.Led.RGB_Indicator;
import org.firstinspires.ftc.teamcode.Mech.MainMech.LimeLight;
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.Servos.GateServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.RightRampServo;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretController;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.VisionPoseCorrector;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;



@Autonomous(name = "SOLO AutoBLUE", group = "Autonomous - SOLO")
public class SOLO_BLUE extends OpMode {



    //TURRET ADJUST -> Has to be equals to first path localization
    private static final HiveTracking.StartPose START_POSE = HiveTracking.StartPose.BLUE_UPAUTO;
    private static final HiveTracking.Alliance alliance = HiveTracking.Alliance.BLUE;

    //SHOOTING
    private final boolean USING_LIMELIGHT = true;
    private boolean CORRECT_ODO = false;

    private Follower follower;

    //MECH
    private final RightRampServo Rightramp  = new RightRampServo();
    private final LeftRampServo  Leftramp   = new LeftRampServo();
    private final Feeder feeder   = new Feeder();
    private final MidTake midTake = new MidTake();
    private final GateServo gate  = new GateServo();
    private final HoodServo hood  = new HoodServo();
    private final RGB_Indicator indicator = new RGB_Indicator();
    private final Color_Sensor sensor = new Color_Sensor();
    private final LimeLight limeLight = new LimeLight();


    private Shooter shooter = new Shooter();


    private HiveTracking hive;
    private TurretController turret;
    private TurretTracking tracker;
    private VisionPoseCorrector vision;
    private VoltageSensor vs;

    private boolean red;


    //STATUS

    private boolean OpenRamp = false;
    private boolean Tracking = true;
    private boolean turretHome = false;   // fim do auto: turret vai para -180 (inicio da TeleOp)
    private boolean Feeding  = false;
    private boolean Shooting = false;
    private boolean Intake   = false;


    //FOR HIVE VERIFYCATION
    private double TYinit;
    private boolean HiveDown;

    //==============================

    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime timeSeeTag = new ElapsedTime();
    private LLResult ll;
    private final ElapsedTime timerVerifyHive = new ElapsedTime();
    private final ElapsedTime semTag = new ElapsedTime();
    private double lastHead, headUnwrapped;
    private double voltage = 12.2;
    private boolean correcting = false, corrected = false;
    private final ElapsedTime corrTimer = new ElapsedTime();
    private double motorPotence = 0;
    private double targetHood = Double.NaN;
    private final MatchLogger log = new MatchLogger();   // CSV para replay/replay.html
    private long lastMsVolt = 0;



    //THE MOST POWERFULLY ClASS
    //Ngl dont need the pedro visualizer
    private AutoPathAuto autoPathAuto;


    @Override
    public void init(){

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        Scheduler.reset();

        follower = Constants.createAuto(hardwareMap);
        follower.setPose(START_POSE.toPose());
        follower.update();

        autoPathAuto = new AutoPathAuto(follower);

        vs = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;

        if (vs != null) voltage = vs.getVoltage();

        //TURRET

        hive = new HiveTracking(START_POSE);
        turret = new TurretController(hardwareMap.get(DcMotorEx.class, "turret"));
        turret.setAngle(-180); // turret comeca enrolada em -180 graus
        tracker = new TurretTracking(turret);
        vision = new VisionPoseCorrector((PinpointLocalizer) follower.localizer);
        shooter = new Shooter(vs);

        feeder.init(hardwareMap);
        midTake.init(hardwareMap);
        Leftramp.init(hardwareMap);
        Rightramp.init(hardwareMap);
        hood.init(hardwareMap);
        gate.init(hardwareMap);
        shooter.init(hardwareMap);
        limeLight.init(hardwareMap);
        indicator.init(hardwareMap);
        sensor.init(hardwareMap, 0.5f);



        red = START_POSE.alliance == HiveTracking.Alliance.BLUE;
        limeLight.TurnON(red, hive.isSideUp());

        lastHead = Math.toDegrees(START_POSE.toPose().heading());
        headUnwrapped = lastHead;


    }

    @Override
    public void start(){
        tracker.reset();
        vision.reset();
        log.open("auto_" + getClass().getSimpleName());
        sensor.ResetBallCounter();
        Leftramp.Position(false);   // rampa sempre fechada
        Rightramp.Position(false);
        autoPathAuto.velocidade(0.8);

        // Atira 3 s -> vai ao garden com o feeder girando -> estaciona
        schedule(
                sequential(
                        SeeingTag(3),
                        atirar(5000),
                        instant(() -> Feeding = true),


                        autoPathAuto.velocidade(0.4),


                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_GARDEN, 3, AutoPathAuto.Heading.FIXO),
                        waitMs(2000),
                        instant(() -> Feeding = false),


                        autoPathAuto.velocidade(0.8),


                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_RIGHT_UP_CORNER, 3, AutoPathAuto.Heading.FIXO), // CORNER
                        instant(() -> { timerVerifyHive.reset(); semTag.reset(); }),
                        instant(() -> TYinit = Double.NaN),
                        waitUntil(() -> hiveCaiu() || timerVerifyHive.seconds() > 1.5),   // sai cedo se cair
                        conditional(
                                this::hiveCaiu,

                                // TRUE
                                sequential(
                                        parallel(
                                                //PASSO 1
                                                sequential(
 autoPathAuto.goTo(HiveTracking.StartPose.BLUE_RIGHT_DOWN_CORNER, 4, AutoPathAuto.Heading.GIRA_NO_TRAJETO), // CORNER antes
 autoPathAuto.goTo(HiveTracking.StartPose.BLUE_DWNFflower, 4, AutoPathAuto.Heading.FIXO)
 ),
                                                sequential(
                                                        waitMs(1200),
                                                        instant(this::OpenArmFlower)
                                                )
                                        ),


                                        autoPathAuto.velocidade(0.4),


                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_DWNGflower, 3, AutoPathAuto.Heading.FIXO),
                                        atirar(5000),
                                        instant(this::CloseArmFlower),


                                        autoPathAuto.velocidade(0.7),


                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_DWNFflower, 5, AutoPathAuto.Heading.FIXO),


                                        autoPathAuto.velocidade(0.8),


                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_RIGHT_DOWN_CORNER, 4, AutoPathAuto.Heading.FIXO), // CORNER antes
                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDFflower, 5, AutoPathAuto.Heading.FIXO),
                                        parallel(
                                                autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDGflower, 4, AutoPathAuto.Heading.GIRA_CEDO),
                                                sequential(
                                                        waitMs(300),
                                                        autoPathAuto.velocidade(0.4)
                                                )
                                        ),
                                        instant(() -> Feeding = true),
                                        waitMs(2800),
                                        instant(() -> {Feeding = false; CloseArmFlower();}),


                                        autoPathAuto.velocidade(0.8),


                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDFflower, 4, AutoPathAuto.Heading.FIXO),
                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_PARK, 8)
                                ),

                                // FALSE: atira -> flower do meio (coleta) -> flower de cima (encaixa) -> atira 7 s -> estaciona
                                sequential(
                                        atirar(2000),

                                        parallel(
                                                autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDFflower, 5, AutoPathAuto.Heading.GIRA_NO_TRAJETO),
                                                sequential(
                                                        waitMs(500),
                                                        instant(this::OpenArmFlower)
                                                )
                                        ),


                                        autoPathAuto.velocidade(0.4),


                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDGflower, 4, AutoPathAuto.Heading.FIXO),
                                        instant(() -> Feeding = true),
                                        waitMs(2800),
                                        instant(() -> {Feeding = false; CloseArmFlower();}),

                                        autoPathAuto.velocidade(0.8),
                                        parallel(
                                                sequential(
 autoPathAuto.goTo(HiveTracking.StartPose.BLUE_RIGHT_DOWN_CORNER, 4, AutoPathAuto.Heading.GIRA_NO_TRAJETO), // CORNER antes
 autoPathAuto.goTo(HiveTracking.StartPose.BLUE_DWNFflower, 4, AutoPathAuto.Heading.FIXO)
 ),
                                                sequential(
                                                        waitMs(1000),
                                                        instant(this::OpenArmFlower)
                                                )
                                        ),

                                        autoPathAuto.velocidade(0.4),
                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_DWNGflower, 3, AutoPathAuto.Heading.FIXO),
                                        atirar(7000),
                                        instant(this::CloseArmFlower),

                                        autoPathAuto.velocidade(0.8),
                                        parallel(
                                                autoPathAuto.goTo(HiveTracking.StartPose.BLUE_PARK, 8),
                                                instant(() -> turretHome = true)
                                        )

                                )
                        )
                )
        );
    }

    @Override
    public void loop(){
        follower.update();
        Scheduler.execute();
        updateMech();

    }

    @Override
    public void stop(){
        log.close();
        CloseArmFlower();
        StoragePosition.LastPose = follower.pose();// taking the final position for teleop
        StoragePosition.alliance = alliance;
        StoragePosition.turretDeg = turret.angleDeg;
        limeLight.TurnOFF();
        hood.stop();
        turret.enabled = false;
        turret.manualPower = 0;
        turret.update(0, voltage);
        Tracking = false;
    }


    // ---------- Comandos ----------


    //Hole path after check's hive
    private Command MainPath(){
        return sequential(
                parallel(
                        sequential(
                                waitMs(800),
                                instant((this::OpenArmFlower))
                        ),
                        autoPathAuto.goTo(
                                HiveTracking.StartPose.BLUE_DWNFflower,
                                5, AutoPathAuto.Heading.GIRA_CEDO)

                ),
                sequential(
                        atirar(2500),
                        autoPathAuto.goTo(
                                HiveTracking.StartPose.BLUE_DWNGflower,
                                5, AutoPathAuto.Heading.FIXO),
                        instant(() -> Feeding = true),
                        waitMs(1000),
                        parallel(
                                instant(this::CloseArmFlower),
                                autoPathAuto.goTo(
                                        HiveTracking.StartPose.BLUE_DWNFflower,
                                        4, AutoPathAuto.Heading.FIXO)
                        ),
                        instant(() -> Feeding = false)
                ),

                corrigirPose(),

                parallel(
                        autoPathAuto.goTo(
                                HiveTracking.StartPose.BLUE_MIDFflower,
                                5, AutoPathAuto.Heading.GIRA_CEDO),
                        sequential(
                                waitMs(1000),
                                instant(this::OpenArmFlower)
                        )
                ),
                sequential(
                        autoPathAuto.goTo(
                                HiveTracking.StartPose.BLUE_MIDGflower,
                                5, AutoPathAuto.Heading.FIXO),
                        instant(() -> Feeding = true),
                        waitMs(1000),
                        parallel(
                                instant(this::CloseArmFlower),
                                autoPathAuto.goTo(
                                        HiveTracking.StartPose.BLUE_DWNFflower,
                                        4, AutoPathAuto.Heading.GIRA_CEDO)
                        ),
                        instant(() -> Feeding = false)
                ),
                parallel(
                        sequential(
                                waitMs(1500),
                                atirar(2000)
                        ),
                        autoPathAuto.goTo(
                                HiveTracking.StartPose.BLUE_Dshoot,
                                5, AutoPathAuto.Heading.FIXO)
                ),
                autoPathAuto.goTo(HiveTracking.StartPose.BLUE_PARK,
                        10, AutoPathAuto.Heading.FIXO)
        );
    }
    private void OpenArmFlower(){
        OpenRamp = true;
    }
    private void CloseArmFlower(){
        OpenRamp = false;
    }
    /** Hive caiu: TY mudou > 5 com a tag vista, ou tag perdida por 300 ms (ignora falha de 1 quadro). */
    private boolean hiveCaiu(){
        if (SeeingTag()) {
            semTag.reset();
            if (Double.isNaN(TYinit)) TYinit = ll.getTy();   // referencia = primeira leitura com tag
            return Math.abs(TYinit - ll.getTy()) > 5;
        }
        return semTag.milliseconds() > 300;
    }

    private boolean SeeingTag(){ // sem timeout
        return ll != null && ll.isValid();
    }
    private Command SeeingTag(double timeSeconds){ // com timeout
        return sequential(
                instant(timeSeeTag::reset),
                waitUntil(() -> SeeingTag() || timeSeeTag.seconds() > timeSeconds)
        );
    }
    /** Espera o gate, alimenta por "ms" e encerra o tiro. */
    private Command atirar(double ms){
        return sequential(
                instant(() -> {Shooting = true; Feeding = true;}),
                waitUntil(this::gateOpen),
                waitMs(1500),
                instant(() -> {Intake = true; Feeding = false;}),
                waitMs(150),
                instant(() -> {Feeding = true; Intake = false;}),
                waitMs(ms-1700),
                fimTiro()
        );
    }

    /** Para feeder e shooter e zera o contador de bolas. */
    private Command fimTiro(){
        return instant(() -> { Shooting = false; Feeding = false; Intake = false; sensor.ResetBallCounter(); });
    }

    /** Liga a correção e espera aplicar uma vez (timeout de 1 s se não ver tag). */
    private Command corrigirPose(){
        return sequential(
                instant(() -> { corrected = false; correcting = true; corrTimer.reset(); }),
                waitUntil(() -> corrected || corrTimer.seconds() > 1.0),
                instant(() -> correcting = false)
        );
    }

    /** Shooter liga; depois de 2,5 s abre o gate e libera feeder e midTake. */
    private boolean gateOpen(){
        return Shooting && timer.seconds() > 2.5;
    }


    // ---------- Mecanismos (todo loop) ----------

    private void updateMech(){

        Pose pose = follower.pose();
        double x = pose.x();
        double y = pose.y();
        double head = Math.toDegrees(pose.heading());

        double diff = head - lastHead;
        if (diff >  180) diff -= 360;
        if (diff < -180) diff += 360;
        headUnwrapped += diff;
        lastHead = head;

        // Bateria (a cada 250 ms)
        long nowMs = System.currentTimeMillis();
        if (vs != null && nowMs - lastMsVolt > 250) {
            voltage = vs.getVoltage();
            lastMsVolt = nowMs;
        }

        limeLight.setSide(red, hive.isSideUp());
        ll = limeLight.getResult();

        // Correção de pose com Limelight
        if (vision.update(ll, x, y, head, turret.angleDeg, vision.getTurnDegPerSec(), CORRECT_ODO && correcting)) {
            corrected = true;
            x = vision.getCorrectedX();
            y = vision.getCorrectedY();
            head = vision.getCorrectedHeadingDeg();
            lastHead = head;
            tracker.onPoseCorrected();
        }

        hive.update(x, y);

        // Turret
        if (Tracking) {
            turret.enabled = true;
            tracker.updateHeading(headUnwrapped);
            tracker.update(USING_LIMELIGHT ? ll : null, hive, x, y, head);
            if (turretHome) turret.setTargetExact(-180);   // depois do tracker, senao ele sobrescreve
            turret.update(turretHome ? 0 : tracker.getTargetVelocity(), voltage);
        } else {
            turret.enabled = false;
            turret.manualPower = 0;
            turret.update(0, voltage);
        }

        // Valores de tiro (segura o último válido)
        double distance = hive.distanceFromTurretToHive(x, y, head); // horizontal, odometria (chave do ValuesToShoot)
        double newMotor = ValuesToShoot.motorPower(distance, hive.getAlliance());
        double newHood  = ValuesToShoot.servoPosition(distance, hive.getAlliance());
        if (!Double.isNaN(newMotor)) motorPotence = newMotor;
        if (!Double.isNaN(newHood))  targetHood = newHood;




        // Shooter ligado: hood forca para baixo (0 = maximo para baixo); desligado: tabela
        if (Shooting) hood.forceDown();
        else hood.goToFraction(targetHood);

        // Shooter | MidTake | Gate | Feeder
        if (!Shooting) timer.reset();   // timer conta desde que o shooter ligou
        shooter.Activate(Shooting, motorPotence);
        midTake.run(gateOpen());
        gate.ShooterIsWorking(gateOpen());

        feeder.activate(Intake, Feeding && (!Shooting || gateOpen()));   // tiro: só com o gate aberto; Intake = RB
        Flower();
        // Contador de bolas -> cor do indicador
        indicator.setColorBasedInNumber(sensor.CountBall(false, 35, 75, 2));

        // LOG: uma linha por loop (odo = Pinpoint antes da Limelight; pose = depois da correcao)
        LogRow.put(log, pose, x, y, head, vision, turret, tracker, Tracking, shooter, motorPotence, distance,
                targetHood, voltage, Shooting, gateOpen(), red);
        log.commit();



    }
    private void Flower(){
        Rightramp.Position(OpenRamp);
        Leftramp.Position(OpenRamp);
    }
}
