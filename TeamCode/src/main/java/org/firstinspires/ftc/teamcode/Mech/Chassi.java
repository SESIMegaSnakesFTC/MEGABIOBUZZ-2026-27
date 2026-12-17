package org.firstinspires.ftc.teamcode.Mech;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Autonomous.pedro.Constants;

/**
 * Chassi pelo Pedro Pathing, com hold position.
 * Motores, direções e Pinpoint são configurados em Autonomous/pedro/Constants.java.
 */
public class Chassi {

    private static final double STICK_DEADZONE = 0.1;
    /** Se for empurrado mais que isso (polegadas), volta por um caminho em vez de só segurar. */
    private static final double MAX_HOLD_ERROR = 3;

    private final Follower follower;
    private Pose holdPose;
    private boolean holding = false;
    private boolean lastButton = false;

    public Chassi(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }

    /**
     * Chame todo loop. y: frente/trás, x: lateral, rx: giro (todos de -1 a 1).
     * Cada aperto de holdButton liga/desliga o hold na posição atual.
     */
    public void drive(double y, double x, double rx, boolean holdButton) {
        if (holdButton && !lastButton) {
            holding = !holding;
            holdPose = follower.pose();
        }
        lastButton = holdButton;

        boolean moved = Math.abs(x) > STICK_DEADZONE || Math.abs(y) > STICK_DEADZONE
                || Math.abs(rx) > STICK_DEADZONE;

        if (!holding || moved) {
            // o Pedro considera lateral e giro positivos para a esquerda
            follower.manual(y, -x * 1.1, -rx);
        } else {
            Pose pose = follower.pose();
            boolean far = Math.abs(holdPose.x() - pose.x()) > MAX_HOLD_ERROR
                    || Math.abs(holdPose.y() - pose.y()) > MAX_HOLD_ERROR;
            if (!far) {
                follower.hold(holdPose);
            } else if (!follower.following()) {
                follower.follow(line(pose, holdPose).constant(holdPose));
            }
        }
        follower.update();
    }

    public boolean isHolding() {
        return holding;
    }

    public Pose getPose() {
        return follower.pose();
    }
}
