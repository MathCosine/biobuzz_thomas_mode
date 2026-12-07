package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightVision;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

/**
 * TUNE: HARDWARE CHECK. Run this first on a new robot (or after rewiring).
 * Checks every wheel direction, the odometry directions, the camera, intake and flywheel.
 */
@TeleOp(name = "Tune: Hardware Check", group = "Tuning")
public class HardwareCheck extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Drivetrain drive = new Drivetrain(hardwareMap);
        Odometry odo = new Odometry(hardwareMap);
        LimelightVision cam = new LimelightVision(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);

        telemetry.addLine("HARDWARE CHECK. Put the robot on a box (wheels off the ground) for the wheel test.");
        telemetry.update();
        waitForStart();

        int goalTag = RobotConfig.BLUE_GOAL_TAG;
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            odo.update();
            if (gamepad1.dpadLeftWasPressed()) goalTag = RobotConfig.BLUE_GOAL_TAG;
            if (gamepad1.dpadRightWasPressed()) goalTag = RobotConfig.RED_GOAL_TAG;
            cam.update(goalTag);

            // Wheels: hold one button to spin ONE wheel. It should spin FORWARD (robot would go forward).
            String wheel = "none (sticks drive normally)";
            if (gamepad1.a) { drive.testWheel(0, 0.3); wheel = "A = FRONT LEFT"; }
            else if (gamepad1.b) { drive.testWheel(2, 0.3); wheel = "B = FRONT RIGHT"; }
            else if (gamepad1.x) { drive.testWheel(1, 0.3); wheel = "X = BACK LEFT"; }
            else if (gamepad1.y) { drive.testWheel(3, 0.3); wheel = "Y = BACK RIGHT"; }
            else drive.drive(-gamepad1.left_stick_y * 0.5, gamepad1.left_stick_x * 0.5, gamepad1.right_stick_x * 0.5, odo.heading);

            intake.setPower(gamepad1.right_bumper ? RobotConfig.INTAKE_POWER : 0);
            shooter.setTargetRpm(gamepad1.left_bumper ? 2000 : 0);
            shooter.update();

            telemetry.addLine("WHEELS: hold A/B/X/Y. Each wheel should spin FORWARD.");
            telemetry.addData("Testing", wheel);
            telemetry.addLine("  wrong way on BOTH left wheels? flip LEFT_SIDE_REVERSED");
            telemetry.addLine("");
            telemetry.addLine("ODOMETRY: push robot forward -> X goes UP. Push left -> Y goes UP. Turn left -> heading goes UP.");
            telemetry.addData("Status", odo.status());
            telemetry.addData("X / Y", "%.1f / %.1f in", odo.x, odo.y);
            telemetry.addData("Heading", "%.1f deg", Math.toDegrees(odo.heading));
            telemetry.addData("Speed", "%.1f in/s, turning %.0f deg/s", odo.speed(), odo.turnRateDeg());
            telemetry.addLine("");
            telemetry.addData("CAMERA", "%s (D-pad left = blue goal %d, right = red goal %d)",
                    cam.isConnected() ? "connected" : "NOT CONNECTED", RobotConfig.BLUE_GOAL_TAG, RobotConfig.RED_GOAL_TAG);
            telemetry.addData("Tags in view", cam.tagsSeen);
            telemetry.addData("Goal " + goalTag, cam.goalVisible
                    ? String.format("%.1f in away, %.1f deg %s", cam.cameraDistanceIn, Math.abs(cam.txDeg), cam.txDeg > 0 ? "right" : "left")
                    : cam.problem);
            telemetry.addData("Motif tag", cam.motifTag < 0 ? "none seen" : String.valueOf(cam.motifTag));
            telemetry.addLine("  measure the real distance with a tape: if it's off, check CAMERA_HEIGHT_IN / GOAL_TAG_HEIGHT_IN");
            telemetry.addLine("");
            telemetry.addLine("Right bumper: intake in.   Left bumper: flywheel 2000 rpm.");
            telemetry.addData("Flywheel", "%.0f rpm (should be positive)", shooter.getRpm());
            telemetry.addData("Battery", "%.1f V", shooter.getVolts());
            telemetry.update();
        }
        cam.stop();
    }
}
