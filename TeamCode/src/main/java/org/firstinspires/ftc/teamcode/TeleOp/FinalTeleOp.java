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
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Autonomous.pedro.AutoPathTeleOp;
import org.firstinspires.ftc.teamcode.Autonomous.pedro.Constants;
import org.firstinspires.ftc.teamcode.Mech.Color_Sensor;
import org.firstinspires.ftc.teamcode.Mech.Led.RGB_Indicator;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Feeder;
import org.firstinspires.ftc.teamcode.Mech.MainMech.FieldCentric;
import org.firstinspires.ftc.teamcode.Mech.MainMech.LimeLight;
import org.firstinspires.ftc.teamcode.Mech.MainMech.MidTake;
import org.firstinspires.ftc.teamcode.Mech.MainMech.Shooter;
import org.firstinspires.ftc.teamcode.Mech.Servos.GateServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.HoodServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.LeftRampServo;
import org.firstinspires.ftc.teamcode.Mech.Servos.RightRampServo;
import org.firstinspires.ftc.teamcode.Mech.StoragePosition;
import org.firstinspires.ftc.teamcode.Mech.TurnOn_TurnOff;
import org.firstinspires.ftc.teamcode.Mech.Turret.HiveTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretController;
import org.firstinspires.ftc.teamcode.Mech.Turret.TurretTracking;
import org.firstinspires.ftc.teamcode.Mech.Turret.VisionPoseCorrector;
import org.firstinspires.ftc.teamcode.Mech.ValuesToShoot;

@Disabled
@TeleOp(name = "Final TeleOp")
public class FinalTeleOp extends LinearOpMode {


    //Initial Pose
    // Sem autônomo antes (null) usa pose/alliance padrão
    private Pose InitialPose = StoragePosition.LastPose != null
            ? StoragePosition.LastPose : null;
    private HiveTracking.Alliance alliance = StoragePosition.alliance != null
            ? StoragePosition.alliance : null;


    //MECH
    private Follower follower;
    private final Feeder feeder = new Feeder();
    private final LeftRampServo Leftramp = new LeftRampServo();
    private final RightRampServo Rightramp = new RightRampServo();
    private final RGB_Indicator indicator = new RGB_Indicator();
    private final Color_Sensor colorSensor = new Color_Sensor();
    private final GateServo gateServo      = new GateServo();
    private VoltageSensor voltageSensor;
    private Shooter shooter;
    private final MidTake midTake = new MidTake();
    private final HoodServo hood = new HoodServo();
    private TurretController turret;
    private TurretTracking tracker;
    private VisionPoseCorrector vision;
    private HiveTracking hive;
    private final LimeLight limelight = new LimeLight();

    //Class of Logic Button
    private final TurnOn_TurnOff logic_button = new TurnOn_TurnOff();

    //Assistent of driver -> Jóxi piqui
    private AutoPathTeleOp autoPathTeleop;

    //VARIABLES

    private boolean lastLB = false, LB_ON = false; //FLOWER
    private boolean lastRT = false, RT_ON = false; //SHOOTER
    private boolean lastA  = false, A_ON  = false; //HOLD POSE
    private boolean lastB  = false, B_ON  = false; //OPERATION MODE
    private boolean lastB2 = false, B2_ON = true; //CHANGE LIMELIGHT OPERATION


    private double holdX;
    private double holdY;
    private Pose lastPose;

    //Indicator -> Balls
    private int QuantBall = 0;


    private final double TIME_GATEms = 700;
    final ElapsedTime Gate_TIMER = new ElapsedTime();
    private double ValueToShootPotence = 0;
    private double ValueToAdjustPose   = Double.NaN;


    public void runOpMode(){

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        while (InitialPose == null){
            telemetry.addLine("Não consegui carregar uma posição inicial.\nDefina pelo dpad player1");
            telemetry.addLine("dpad esquerdo -> RED_PARK");
            telemetry.addLine("dpad direito  -> BLUE_PARK");

            InitialPose = gamepad1.dpad_left ? HiveTracking.StartPose.RED_PARK.toPose()
                    : (gamepad1.dpad_right ? HiveTracking.StartPose.BLUE_PARK.toPose() : null);
        }

        if (InitialPose.equals(HiveTracking.StartPose.RED_PARK.toPose()))
            alliance = HiveTracking.Alliance.RED;
        else alliance= HiveTracking.Alliance.BLUE;


        follower = Constants.create(hardwareMap);
        follower.setPose(InitialPose);
        follower.manual(0,0,0);
        follower.update();

        autoPathTeleop = new AutoPathTeleOp(follower);

        turret = new TurretController(hardwareMap.get(DcMotorEx.class, "turret"));
        turret.angleDeg = 400; // Has to be defined
        voltageSensor = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;
        tracker = new TurretTracking(turret);
        vision  = new VisionPoseCorrector((PinpointLocalizer) follower.localizer);

        //MECH

        shooter = new Shooter(voltageSensor);
        hive = new HiveTracking(InitialPose, alliance);

        init_mech(hardwareMap);

        //FIELD CENTRIC -> driver heading

        FieldCentric fieldCentric = new FieldCentric(follower);
        fieldCentric.resetHeading();

        boolean red = alliance == HiveTracking.Alliance.RED;


        limelight.TurnON(red, hive.isSideUp());
        waitForStart();
        vision.reset();
        while(opModeIsActive()){


            double LLdistance = limelight.getDistance();
            double Shooter = ValuesToShoot.motorPower(LLdistance);
            double Hood    = ValuesToShoot.servoPosition(LLdistance);
            if(!Double.isNaN(Shooter)) ValueToShootPotence = Shooter;
            if(!Double.isNaN(Hood))    ValueToAdjustPose   = Hood;


            double x  = gamepad1.left_stick_x;
            double y  = gamepad1.left_stick_y;
            double rx = gamepad1.right_stick_x;
            Pose pose = follower.pose();
            double heading = Math.toDegrees(follower.pose().heading());

            //Logic Button's

            B_ON = logic_button.IsActivate(gamepad1.b, lastB, B_ON);
            lastB = gamepad1.b;

            A_ON = logic_button.IsActivate(gamepad1.a, lastA, A_ON);

            LB_ON = logic_button.IsActivate(gamepad1.left_bumper, lastLB, LB_ON);
            lastLB = gamepad1.left_bumper;

            if (RT_ON && gamepad1.right_trigger > 0.5){ //GOINTG TO TURN OFF
                colorSensor.ResetBallCounter();
                EndShoot();
            }
            if (gamepad1.right_trigger > 0.5 && !lastRT && !RT_ON) Gate_TIMER.reset();



            RT_ON = logic_button.IsActivate(gamepad1.right_trigger > 0.5,
                    lastRT, RT_ON);
            lastRT = gamepad1.right_trigger > 0.5;

            B2_ON = logic_button.IsActivate(gamepad2.b, lastB2, B2_ON);
            lastB2 = gamepad2.b;



            if (gamepad1.a && !lastA){
                holdX = follower.pose().x();
                holdY = follower.pose().y();
                lastPose = follower.pose();
            } lastA = gamepad1.a;


                         //BALLS COUNTER
            QuantBall = colorSensor.CountBall(false, 35, 75, 2);
            if (gamepad2.options) colorSensor.ResetBallCounter();

            indicator.setColorBasedInNumber(QuantBall);

            //====================================================================================

                         //Turret

            limelight.setSide(red, hive.isSideUp());
            LLResult result = limelight.getResult();

            hive.update(pose.x(), pose.y());
            boolean corrected = vision.update(result, pose.x(),
                    pose.y(), pose.heading(), turret.angleDeg, turret.velDegPerSec,
                    gamepad2.a);


            if (corrected){
                tracker.updateHeading(heading);
                tracker.update(result, hive, pose.x(), pose.y(), heading);
            }

            turret.enabled = B2_ON;
            turret.manualPower = turret.enabled ?
                    gamepad2.right_trigger - gamepad2.left_trigger
                    : 0;
            turret.update(tracker.getTargetVelocity(), voltageSensor.getVoltage());

            //====================================================================================


                         //Hood Adjust :)

            hood.hoodAjust(ValueToAdjustPose, feeder.getHoodPos());//External encoder in port 0 in expansion

                         //Shoot
            Shoot();

            //====================================================================================

            //AutoPath -> Movement
            boolean mooved = Math.abs(x) > 0.1 || Math.abs(y) > 0.1 || Math.abs(rx) > 0.1;
            boolean PosPressed = gamepad1.dpad_left || gamepad1.dpad_right
                    || gamepad1.dpad_up || gamepad1.dpad_down;

            if (mooved){
                DrivePowers power = B_ON ? fieldCentric.powers(x, y, rx) : new DrivePowers(y,x,rx);
                follower.manual(power);
                follower.update();
            }
            else if(!PosPressed && !follower.following()){
                autoPathTeleop.HoldPosition(follower,lastPose, holdX, holdY, pose.x(), pose.y());
            }
            else{
                autoPathTeleop.GoToPosition(red && gamepad1.dpad_right,
                        !red && gamepad1.dpad_right, gamepad1.dpad_up, gamepad1.dpad_down,
                        false, false, false, false);
            }

            if (gamepad1.options) fieldCentric.resetHeading();


            //====================================================================================

                         //FLOWER

            Flower();


        }
    }
    private void Flower(){
        Leftramp.Position(LB_ON);
        Rightramp.Position(LB_ON);
    }
    private void Shoot(){
        shooter.Activate(RT_ON, ValueToShootPotence);
        midTake.spin(true, false);
        feeder.activate(false, true);
        gateServo.ShooterIsWorking(getTimeGate() > TIME_GATEms);
    }
    public double getTimeGate(){
        return Gate_TIMER.milliseconds();
    }
    private void EndShoot(){
        feeder.activate(false, false);
        shooter.Activate(false, 0);
        gateServo.ShooterIsWorking(false);
    }
    private void init_mech(HardwareMap hardwareMap){
        feeder.init(hardwareMap);
        Leftramp.init(hardwareMap);
        Rightramp.init(hardwareMap);
        colorSensor.init(hardwareMap, 2.0f);
        indicator.init(hardwareMap);
        midTake.init(hardwareMap);
        hood.init(hardwareMap);
        limelight.init(hardwareMap);
        gateServo.init(hardwareMap);
        shooter.init(hardwareMap);
    }
}
