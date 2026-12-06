package org.firstinspires.ftc.teamcode.Autonomous.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Esqueleto: o robo so anda pelos pontos desenhados no Visualizer.
 * Sem shooter, feeder, turret ou qualquer outro mecanismo.
 */
@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start       = poseFactory.of(60, 8, 90);
    private final Pose point1      = poseFactory.of(9, 8, 180);
    private final Pose point2Start = poseFactory.of(9, 8, 180);
    private final Pose point2      = poseFactory.of(36.0382, 118.2015, 60);
    private final Pose point3      = poseFactory.of(40.8332, 127.9881, 63.8972);
    private final Pose point4      = poseFactory.of(28.9487, 47.3446, -98.3834);
    private final Pose point5      = poseFactory.of(15.1309, 47.4297, 179.6472);
    private final Pose point6      = poseFactory.of(16.75, 103.75, 180);

    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Distancia ate o fim do trecho", follower.distanceToEndpoint());
                telemetry.addData("Trecho", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, point1).tangent();
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }
}
