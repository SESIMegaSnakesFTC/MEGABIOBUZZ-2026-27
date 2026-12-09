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

import org.firstinspires.ftc.teamcode.Autonomous.pedro.AutoPathTeleOp;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.Constants;
import org.firstinspires.ftc.teamcode.Mech.Color_Sensor;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.MainMech.FieldCentric;
import org.firstinspires.ftc.teamcode.Mech.MainMech.LimeLight;
import org.firstinspires.ftc.teamcode.Mech.Led.RGB_Indicator;
import org.firstinspires.ftc.teamcode.Mech.Servos.LeftRampServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.RightRampServo;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretController;
import org.firstinspires.ftc.teamcode.Mech.Turret.VisionPoseCorrector;

@Disabled
@TeleOp(name = "RedTeleTurret", group = "TeleOp")
public class RedTeleTurret extends LinearOpMode {

    //INSTANCE
    private static final HiveTracking.StartPose START = HiveTracking.StartPose.RED_DOWN;
    Follower follower;
    TurretController turret;
    VoltageSensor volt;
    Feeder   feeder = new Feeder();
    RightRampServo Rightramp  = new RightRampServo();
    LeftRampServo Leftramp   = new LeftRampServo();
    AutoPathTeleOp autoPathTeleOp;
    TurnOn_TurnOff button = new TurnOn_TurnOff();
    RGB_Indicator indicator = new RGB_Indicator();
    Color_Sensor sensor = new Color_Sensor();
    LimeLight limeLight = new LimeLight();
    VisionPoseCorrector vision;
    HiveTracking hive;


    //BUTTON'S

    boolean lastLB = false, FLOWER_DOWN = false;
    boolean lastReset = false;
    boolean lastHold = false, Hold = false;
    boolean lastMode = false, Mode = false;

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

        turret = new TurretController(hardwareMap.get(DcMotorEx.class, "turret"));
        turret.angleDeg = 0;
        volt = hardwareMap.voltageSensor.iterator().hasNext()
                    ? hardwareMap.voltageSensor.iterator().next()
                    : null;
        feeder.init(hardwareMap);
        Rightramp.init(hardwareMap);
        Leftramp.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(START.toPose());
        follower.manual(0,0,0);
        follower.update();


        hive = new HiveTracking(START);
        vision = new VisionPoseCorrector((PinpointLocalizer) follower.localizer);
        limeLight.init(hardwareMap);
        boolean red = START.alliance == HiveTracking.Alliance.RED;
        limeLight.TurnON(red, hive.isSideUp());

        autoPathTeleOp = new AutoPathTeleOp(follower);
        FieldCentric fieldCentric = new FieldCentric(follower);
        fieldCentric.resetHeading();

        indicator.init(hardwareMap);
        indicator.setColorBasedInNumber(0);
        sensor.init(hardwareMap, 0.5f);


        waitForStart();
        vision.reset();
        while(opModeIsActive()){


            double x  = gamepad1.left_stick_x;
            double y  = gamepad1.left_stick_y;
            double rx = gamepad1.right_stick_x;
            Pose pose =  follower.pose();


            // TURN ON/OFF

            FLOWER_DOWN = button.IsActivate(gamepad1.left_bumper, lastLB, FLOWER_DOWN);
            lastLB = gamepad1.left_bumper;

            Mode  = button.IsActivate(gamepad1.b, lastMode, Mode);
            lastMode = gamepad1.b;

            Hold  = button.IsActivate(gamepad1.a, lastHold, Hold);


            boolean reset = gamepad1.options && !lastReset;
            lastReset = gamepad1.options;


            if (gamepad1.a && !lastHold){
                holdPos = pose;
                holdX   = Math.round(pose.x());
                holdY   = Math.round(pose.y());
            } lastHold  = gamepad1.a;


            boolean moved = Math.abs(x) > 0.1 || Math.abs(y) > 0.1 || Math.abs(rx) > 0.1;
            boolean PosPressed = gamepad1.dpad_left || gamepad1.dpad_right
                    || gamepad1.dpad_down || gamepad1.dpad_up;



            /*if (moved){

            }
            else if (Hold && holdPos != null) Hold = true;//autoPathTeleOp.HoldPosition(follower, holdPos, holdX, holdY, pose.x(), pose.y());

            else if (!PosPressed && !follower.following()) follower.manual(0,0,0);

            else autoPathTeleOp.GoToPosition(false, gamepad1.dpad_right,
                        gamepad1.dpad_down, gamepad1.dpad_up,
                        false, false, false, false );*/

            if (reset) fieldCentric.resetHeading();

            DrivePowers p = Mode ? fieldCentric.powers(x, y, rx) : new DrivePowers(y, x, rx);
            follower.manual(p);


            follower.update();

            // Limelight corrige a pose do Pinpoint (X segurado aplica; solto so mede)
            Pose cur = follower.pose();
            limeLight.setSide(red, hive.isSideUp());
            LLResult ll = limeLight.getResult();
            vision.update(ll, cur.x(), cur.y(), Math.toDegrees(cur.heading()),
                    turret.angleDeg, turret.velDegPerSec, gamepad1.x);
            hive.update(follower.pose().x(), follower.pose().y());

            feeder.activate(gamepad1.y, gamepad1.right_bumper);

            turret.manualPower = gamepad1.right_trigger - gamepad1.left_trigger;
            turret.update(0, volt.getVoltage());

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
            telemetry.addLine("L3 para reset");
            telemetry.addLine("====================================");
            telemetry.addData("Servo Position", FLOWER_DOWN ? 1 : 0);
            telemetry.addLine();
            telemetry.addLine("====================================");
            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Vision", vision.getStatus() + " | correcoes: " + vision.getCorrections());
            telemetry.addData("Turret ang", turret.angleDeg);
            telemetry.addData("Turret power", turret.getLastPower());
            telemetry.addData("Potência Direita", gamepad1.right_trigger);
            telemetry.addData("Manual Power", turret.manualPower);
            telemetry.addData("Turret Angle", turret.angleDeg);
            telemetry.update();



        }
        limeLight.TurnOFF();
        turret.manualPower = 0;
        turret.update(0, volt.getVoltage());
        Leftramp.Position(false);
        Rightramp.Position(false);
    }
    private void Flower(){
        Rightramp.Position(FLOWER_DOWN);
        Leftramp.Position(FLOWER_DOWN);
    }
}
