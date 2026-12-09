package org.firstinspires.ftc.teamcode.Autonomous.pedro.Ivy.BLUE;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.limelightvision.LLResult;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.AutoPathAuto;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.AutoRoute;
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
import org.firstinspires.ftc.teamcode.Mech.Servos.LeftRampServo;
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




@Autonomous(name = "AutoBLUE", group = "Autonomous")
public class BLUE extends OpMode {




    //TURRET ADJUST -> Has to be equals to first path localization
    private static final HiveTracking.StartPose START_POSE = HiveTracking.StartPose.BLUE_UPAUTO;
    private static final HiveTracking.Alliance alliance = HiveTracking.Alliance.BLUE;

    //SHOOTING
    private static final boolean USING_LIMELIGHT = true;
    private boolean CORRECT_ODO = false;
    private final float TIME_GATE = 0.7f;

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
    private boolean Feeding  = false;
    private boolean Shooting = false;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime timeSeeTag = new ElapsedTime();
    private LLResult ll;

    private double lastHead, headUnwrapped;
    private double voltage = 12.2;
    private boolean correcting = false, corrected = false;
    private final ElapsedTime corrTimer = new ElapsedTime();
    private double motorPotence = 0;
    private double targetHood = Double.NaN;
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

        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE.toPose());   // START_POSE tem que ser igual ao inicio do path1
        follower.update();

        autoPathAuto = new AutoPathAuto(follower);

        vs = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;

        if (vs != null) voltage = vs.getVoltage();

        //TURRET

        hive = new HiveTracking(START_POSE);
        turret = new TurretController(hardwareMap.get(DcMotorEx.class, "turret"));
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



        red = START_POSE.alliance == HiveTracking.Alliance.RED;
        limeLight.TurnON(red, hive.isSideUp());

        lastHead = Math.toDegrees(START_POSE.toPose().heading());
        headUnwrapped = lastHead;
    }

    @Override
    public void start(){
        tracker.reset();
        vision.reset();
        sensor.ResetBallCounter();


        schedule(
                sequential(
                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_GARDEN, 5, AutoPathAuto.Heading.FIXO),
                        waitMs(1000),
                        //THAT MAKES THE RC GOESS BY THE CORNERS -> EXACTIY POSITION
                        instant(() -> AutoRoute.CORTE = 0),
                        parallel(
                               autoPathAuto.goTo(HiveTracking.StartPose.RIGHT_UP_CORNER, 5, AutoPathAuto.Heading.FIXO),
                               sequential(
                                        waitMs(900),
                                        instant(this::OpenArmFlower)
                                )
                        ),

                        instant(() -> AutoRoute.CORTE = 1),
                        waitMs(300),
                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_DWNGflower, 5, AutoPathAuto.Heading.FIXO),
                        waitMs(900),
                        instant(this::CloseArmFlower),
                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_DWNFflower, 5, AutoPathAuto.Heading.FIXO),
                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDFflower, 5, AutoPathAuto.Heading.GIRA_NO_TRAJETO),
                        parallel(
                                instant(this::OpenArmFlower),
                                sequential(
                                        waitMs(600),
                                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDGflower, 5, AutoPathAuto.Heading.FIXO)
                                )
                        ),
                        waitMs(500),
                        instant(this::CloseArmFlower),
                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_MIDFflower,5, AutoPathAuto.Heading.FIXO),
                        autoPathAuto.goTo(HiveTracking.StartPose.BLUE_PARK, 5, AutoPathAuto.Heading.FIXO)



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

    private boolean SeeingTag(){ //NO TIMEOUT
        return ll != null && ll.isValid();
    }
    private Command SeeingTag(double timeSeconds){ //WITH TIMEOUT
        return sequential(
                instant(timeSeeTag::reset),
                waitUntil(() -> SeeingTag() || timeSeeTag.seconds() > timeSeconds)
        );
    }
    private void OpenArmFlower(){
        OpenRamp = true;
    }
    private void CloseArmFlower(){
        OpenRamp = false;
    }
    /** Espera o gate, alimenta por "ms" e encerra o tiro. */
    private Command atirar(double ms){
        return sequential(
                instant(() -> {Shooting = true; Feeding = true;}),
                waitUntil(this::gateOpen),
                waitMs(ms),
                fimTiro()
        );
    }

    /** Para feeder e shooter e zera o contador de bolas. */
    private Command fimTiro(){
        return instant(() -> { Feeding = false; Shooting = false; sensor.ResetBallCounter(); });
    }

    /** Liga a correção e espera aplicar uma vez (timeout de 1 s se não ver tag). */
    private Command corrigirPose(){
        return sequential(
                instant(() -> { corrected = false; correcting = true; corrTimer.reset(); }),
                waitUntil(() -> corrected || corrTimer.seconds() > 1.0),
                instant(() -> correcting = false)
        );
    }

    private boolean gateOpen(){
        return Shooting && timer.seconds() > TIME_GATE;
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
            turret.update(tracker.getTargetVelocity(), voltage);
        } else {
            turret.enabled = false;
            turret.manualPower = 0;
            turret.update(0, voltage);
        }

        // Valores de tiro (segura o último válido)
        double distance = limeLight.getDistance();
        double newMotor = ValuesToShoot.motorPower(distance);
        double newHood  = ValuesToShoot.servoPosition(distance);
        if (!Double.isNaN(newMotor)) motorPotence = newMotor;
        if (!Double.isNaN(newHood))  targetHood = newHood;

        if (Tracking) hood.hoodAjust(targetHood, feeder.getHoodPos());
        else hood.stop();

        // Shooter | MidTake | Gate | Feeder
        if (!Shooting) timer.reset();   // timer conta desde que o shooter ligou
        shooter.Activate(Shooting, motorPotence);
        midTake.spin(false, Shooting);
        gate.ShooterIsWorking(gateOpen());
        feeder.activate(Feeding && gateOpen(), false);   // só alimenta com o gate aberto
        Flower();
        // Contador de bolas -> cor do indicador
        indicator.setColorBasedInNumber(sensor.CountBall(false, 35, 75, 2));
    }

    private void Flower(){
        Rightramp.Position(OpenRamp);
        Leftramp.Position(OpenRamp);
    }
}

