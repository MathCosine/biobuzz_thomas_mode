package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.shooting.ShotSolver;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightVision;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.List;

/**
 * SIMPLE AUTONOMOUS: drive to the shooting spot (spinning up on the way), shoot every ball, park.
 * Positions are in RobotConfig (AUTONOMOUS section).
 *
 * Needs Pedro Pathing to be TUNED first (run "Tuning" in the Pedro Pathing group).
 * Until then the robot may drive the wrong way or wobble.
 */
public abstract class AutoBase extends LinearOpMode {

    protected abstract Alliance alliance();

    private enum Phase { DRIVE_TO_SHOOT, SHOOT, DRIVE_TO_PARK, DONE }

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Follower follower = Constants.createFollower(hardwareMap);
        LimelightVision cam = new LimelightVision(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);
        new Intake(hardwareMap); // makes sure the intake starts stopped
        ShotSolver table = new ShotSolver(); // only used for its RPM table here
        int goalTag = alliance().goalTag();

        boolean blue = alliance() == Alliance.BLUE;
        Pose start = blue ? pose(RobotConfig.BLUE_START_X, RobotConfig.BLUE_START_Y, RobotConfig.BLUE_START_H)
                : pose(RobotConfig.RED_START_X, RobotConfig.RED_START_Y, RobotConfig.RED_START_H);
        Pose shoot = blue ? pose(RobotConfig.BLUE_SHOOT_X, RobotConfig.BLUE_SHOOT_Y, RobotConfig.BLUE_SHOOT_H)
                : pose(RobotConfig.RED_SHOOT_X, RobotConfig.RED_SHOOT_Y, RobotConfig.RED_SHOOT_H);
        Pose park = blue ? pose(RobotConfig.BLUE_PARK_X, RobotConfig.BLUE_PARK_Y, RobotConfig.BLUE_PARK_H)
                : pose(RobotConfig.RED_PARK_X, RobotConfig.RED_PARK_Y, RobotConfig.RED_PARK_H);

        follower.setStartingPose(start);
        PathChain toShoot = follower.pathBuilder()
                .addPath(new BezierLine(start, shoot))
                .setLinearHeadingInterpolation(start.getHeading(), shoot.getHeading())
                .build();
        PathChain toPark = follower.pathBuilder()
                .addPath(new BezierLine(shoot, park))
                .setLinearHeadingInterpolation(shoot.getHeading(), park.getHeading())
                .build();

        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            cam.update(goalTag);
            telemetry.addLine("BioBuzz Auto - " + alliance());
            telemetry.addData("Start", "x %.0f  y %.0f  heading %.0f", start.getX(), start.getY(), Math.toDegrees(start.getHeading()));
            telemetry.addData("Camera", cam.goalVisible ? "sees goal" : cam.problem);
            telemetry.addLine("Place the robot exactly at the start position. Press START.");
            telemetry.update();
        }
        if (isStopRequested()) {
            cam.stop();
            return;
        }

        follower.followPath(toShoot, true);
        Phase phase = Phase.DRIVE_TO_SHOOT;
        ElapsedTime phaseTimer = new ElapsedTime();
        double shootRpm = RobotConfig.AUTO_SHOOT_RPM;
        boolean rpmFromCamera = false;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            cam.update(goalTag);

            // If the camera can see the goal, use the shot table. Otherwise the fixed AUTO_SHOOT_RPM.
            if (cam.goalVisible && phase != Phase.SHOOT) {
                double d = Math.hypot(cam.goalForwardIn - RobotConfig.SHOOTER_FORWARD_IN, cam.goalLeftIn - RobotConfig.SHOOTER_LEFT_IN);
                shootRpm = table.tableRpm(d);
                rpmFromCamera = true;
            }
            boolean spin = phase == Phase.DRIVE_TO_SHOOT || phase == Phase.SHOOT;
            shooter.setTargetRpm(spin ? shootRpm : 0);
            shooter.update();

            switch (phase) {
                case DRIVE_TO_SHOOT:
                    if (!follower.isBusy()) {
                        phase = Phase.SHOOT;
                        phaseTimer.reset();
                    }
                    break;
                case SHOOT:
                    // Wait-for-speed between every ball, same as TeleOp.
                    if (!feeder.isBusy() && !feeder.isEmpty() && shooter.atSpeed()) feeder.fireNext();
                    boolean done = feeder.isEmpty() && !feeder.isBusy();
                    if (done || phaseTimer.seconds() > RobotConfig.AUTO_SHOOT_TIMEOUT_SEC) {
                        follower.followPath(toPark, true);
                        phase = Phase.DRIVE_TO_PARK;
                    }
                    break;
                case DRIVE_TO_PARK:
                    if (!follower.isBusy()) phase = Phase.DONE;
                    break;
                default:
                    break;
            }
            feeder.update(phase == Phase.SHOOT);

            Pose p = follower.getPose();
            telemetry.addData("Phase", phase);
            telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
            telemetry.addData("Flywheel", "%.0f / %.0f rpm (%s)", shooter.getRpm(), shooter.getTargetRpm(),
                    rpmFromCamera ? "from camera" : "AUTO_SHOOT_RPM");
            telemetry.addData("Balls shot", feeder.getBallsShot());
            telemetry.update();
        }
        cam.stop();
    }

    private static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }
}
