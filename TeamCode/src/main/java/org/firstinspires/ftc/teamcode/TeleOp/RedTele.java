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
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Servos.GateServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.LeftRampServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.RightRampServo;
import org.firstinspires.ftc.teamcode.Mech.StoragePosition;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretController;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.VisionPoseCorrector;

@TeleOp(name = "RedTele", group = "TeleOp")
public class RedTele extends LinearOpMode {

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


    ElapsedTime gateTime = new ElapsedTime();
    //BUTTON'S

    boolean lastLB = false, FLOWER_DOWN = false;
    boolean lastReset = false;
    boolean lastHold = false, Hold = false;
    boolean lastMode = false, Mode = false;
    boolean lastRT = false, RT_ON = false;
    boolean lastTrack = false, Track = false;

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

        // Lido aqui (nao em static final) para pegar o autonomo que acabou de rodar
        Pose start = StoragePosition.LastPose != null ? StoragePosition.LastPose : DEFAULT_START;
        HiveTracking.Alliance alliance = StoragePosition.alliance != null
                ? StoragePosition.alliance : HiveTracking.Alliance.RED;
        boolean red = alliance == HiveTracking.Alliance.RED;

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


        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.manual(0,0,0);
        follower.update();


        hive = new HiveTracking(start, alliance);
        vision = new VisionPoseCorrector((PinpointLocalizer) follower.localizer);
        limeLight.init(hardwareMap);

        limeLight.TurnON(red, hive.isSideUp());

        autoPathTeleOp = new AutoPathTeleOp(follower);
        FieldCentric fieldCentric = new FieldCentric(follower);
        fieldCentric.resetHeading();

        indicator.init(hardwareMap);
        indicator.setColorBasedInNumber(0);
        sensor.init(hardwareMap, 0.5f);


        gateServo.ShooterIsWorking(false);
        telemetry.addData("Pose inicial", "%s (%.1f, %.1f, %.0f)",
                StoragePosition.LastPose != null ? "AUTONOMO" : "PADRAO",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Turret inicial", "%.1f", turret.angleDeg);
        telemetry.update();
        waitForStart();
        lastRaw = Math.toDegrees(follower.pose().heading());
        vision.reset();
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

            else autoPathTeleOp.GoToPosition(gamepad1.dpad_left, false,
                        gamepad1.dpad_down, gamepad1.dpad_up,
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

            feeder.activate(gamepad1.y, gamepad1.right_bumper);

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
                turret.manualPower = gamepad2.right_trigger - gamepad2.left_trigger;
                turret.update(0, v);
            }


            shooter.Activate(RT_ON, 1500);
            midTake.Activate(RT_ON, 2, 15.5, 0, 0, 15);
            //midTake.runWithout(RT_ON, 0.8f);

            gateServo.ShooterIsWorking(RT_ON && gateTime.milliseconds() > 800);

            //BALL's COUNTER


            Quant = sensor.CountBall(false, 35, 75, 2);
            if (gamepad1.left_stick_button) sensor.ResetBallCounter();

            //COLOR BASED IN BALL's COUNTER

            indicator.setColorBasedInNumber(Quant);


            //FLOWER SERVO
            Flower();



            telemetry.addData("Mode", Mode ? "FieldCentric" : "Normal");
            telemetry.addData("Holding", Hold);
            telemetry.addData("BALL", Quant);
            telemetry.addLine("====================================");
            telemetry.addData("Tracking (g2 A)", Track ? tracker.state : "OFF");
            telemetry.addData("Travado", Track && tracker.isLocked());
            telemetry.addData("Alvo / ang", "%.1f / %.1f", turret.getTarget(), turret.angleDeg);
            telemetry.addData("Bias", "%.1f", tracker.getOdoBias());
            telemetry.addData("Vision", vision.getStatus() + " | correcoes: " + vision.getCorrections());
            telemetry.addData("Turret ang", turret.angleDeg);
            telemetry.addData("Turret power", turret.getLastPower());
            telemetry.addData("Potência Direita", gamepad1.right_trigger);
            telemetry.addData("Manual Power", turret.manualPower);
            telemetry.addData("Turret Angle", turret.angleDeg);
            telemetry.update();



        }
        limeLight.TurnOFF();
        turret.enabled = false;
        turret.manualPower = 0;
        turret.update(0, volt != null ? volt.getVoltage() : 12.0);
        // Partida acabou: nao reaproveitar esta pose numa TeleOp futura sem autonomo
        StoragePosition.LastPose = null;
        StoragePosition.alliance = null;
        StoragePosition.turretDeg = null;
        Leftramp.Position(false);
        Rightramp.Position(false);
        gateServo.ShooterIsWorking(false);
    }
    private void Flower(){
        Rightramp.Position(FLOWER_DOWN);
        Leftramp.Position(FLOWER_DOWN);
    }
}
