package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.shooting.DriverLights;
import org.firstinspires.ftc.teamcode.shooting.ShotSolver;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightVision;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.List;

/**
 * THE COMPETITION TELEOP. TeleOpBlue and TeleOpRed just pick the alliance and run this.
 *
 * DRIVER (gamepad 1)
 *   Left stick ........ drive             Right stick X ... turn
 *   Right bumper ...... slow mode (hold)
 *   Left trigger ...... AIM: robot turns to the goal + flywheel spins up (hold)
 *   Right trigger ..... FIRE WHEN READY: aims, and releases each ball only when it's safe (hold)
 *   Y ................. FORCE FIRE one ball right now (skips all checks)
 *   A ................. intake on/off (also resets the ball count = "I'm reloading")
 *   B ................. spit balls out (hold)
 *   X ................. flywheel on/off (keep it spinning between shots)
 *   D-pad up/down ..... RPM trim +/-        D-pad left/right ... aim trim left/right
 *   BACK .............. field-centric: "the way the robot faces now is away from me"
 *
 * OPERATOR (gamepad 2): manual backup
 *   X kicker toggle / Y gate toggle / Left bumper lastPollen toggle / A reset ball count
 *   B force fire one ball / D-pad up/down RPM trim
 *
 * CONTROLLER LIGHT: green = LOCKED (all should go in), yellow = READY, red = not ready, purple = no goal.
 */
public abstract class MainTeleOp extends LinearOpMode {

    protected abstract Alliance alliance();

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);

        // Bulk reading: get every motor/encoder value from each hub in ONE message per loop
        // instead of one message per value. Big speed-up. The cache must be cleared every loop.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Drivetrain drive = new Drivetrain(hardwareMap);
        Odometry odo = new Odometry(hardwareMap);
        LimelightVision cam = new LimelightVision(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        ShotSolver solver = new ShotSolver();
        DriverLights lights1 = new DriverLights(gamepad1);
        DriverLights lights2 = new DriverLights(gamepad2);
        int goalTag = alliance().goalTag();

        // ---------------- INIT: show what's working, move nothing ----------------
        while (opModeInInit()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            odo.update();
            cam.update(goalTag);
            solver.update(odo, cam, shooter);
            telemetry.addLine("BioBuzz TeleOp - " + alliance() + " (goal tag " + goalTag + ")");
            telemetry.addData("Shot table", solver.tableSource);
            telemetry.addData("Odometry", odo.status());
            telemetry.addData("Camera", cam.goalVisible
                    ? String.format("sees goal, %.0f in away", solver.realDistanceIn) : cam.problem);
            telemetry.addLine("Keep the robot still during INIT, then press START.");
            telemetry.update();
        }
        if (isStopRequested()) {
            cam.stop();
            return;
        }

        boolean intakeOn = false;
        boolean shooterOn = false;
        boolean firePrev = false;
        double loopMs = 0;
        ElapsedTime loopTimer = new ElapsedTime();

        // ---------------- MAIN LOOP: runs ~100 times per second ----------------
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            odo.update();
            cam.update(goalTag);

            // ---- buttons ----
            boolean aim = gamepad1.left_trigger > 0.3;
            boolean fire = gamepad1.right_trigger > 0.3;
            boolean firePressed = fire && !firePrev;
            firePrev = fire;
            boolean forceFire = gamepad1.yWasPressed() || gamepad2.bWasPressed();

            if (gamepad1.aWasPressed()) {
                intakeOn = !intakeOn;
                if (intakeOn) feeder.resetCount(); // intaking = reloading
            }
            if (gamepad1.xWasPressed()) shooterOn = !shooterOn;
            if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) solver.rpmTrim += RobotConfig.RPM_TRIM_STEP;
            if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) solver.rpmTrim -= RobotConfig.RPM_TRIM_STEP;
            if (gamepad1.dpadLeftWasPressed()) solver.aimTrimDeg += RobotConfig.AIM_TRIM_STEP_DEG;
            if (gamepad1.dpadRightWasPressed()) solver.aimTrimDeg -= RobotConfig.AIM_TRIM_STEP_DEG;
            if (gamepad1.backWasPressed()) drive.resetFieldHeading(odo.heading);

            if (gamepad2.xWasPressed()) feeder.manualKick = !feeder.manualKick;
            if (gamepad2.yWasPressed()) feeder.manualGateClosed = !feeder.manualGateClosed;
            if (gamepad2.leftBumperWasPressed()) feeder.manualLast = !feeder.manualLast;
            if (gamepad2.aWasPressed()) feeder.resetCount();

            // ---- the brain ----
            solver.update(odo, cam, shooter);

            // ---- flywheel ----
            boolean wantSpin = shooterOn || aim || fire || forceFire || feeder.isBusy();
            shooter.setTargetRpm(wantSpin ? solver.targetRpm : RobotConfig.SHOOTER_IDLE_RPM);
            shooter.update();

            // ---- firing ----
            if ((firePressed || forceFire) && feeder.isEmpty()) feeder.resetCount(); // new volley after a full one
            if (forceFire) {
                feeder.fireNext();
            } else if (fire && solver.ready && !feeder.isEmpty()) {
                feeder.fireNext(); // only fires if the last shot has finished; waits for the flywheel to recover
            }
            boolean volley = fire || feeder.isBusy();
            feeder.update(volley);

            // ---- intake ----
            double intakePower = 0;
            if (gamepad1.b) intakePower = -RobotConfig.INTAKE_POWER;
            else if (intakeOn) intakePower = RobotConfig.INTAKE_POWER;
            if (volley && RobotConfig.INTAKE_POWER_WHILE_SHOOTING > 0) intakePower = RobotConfig.INTAKE_POWER_WHILE_SHOOTING;
            intake.setPower(intakePower);

            // ---- driving ----
            double scale = gamepad1.right_bumper ? RobotConfig.SLOW_MODE_SCALE : 1.0;
            double forward = deadzone(-gamepad1.left_stick_y) * scale;
            double right = deadzone(gamepad1.left_stick_x) * scale;
            double turn = deadzone(gamepad1.right_stick_x) * scale;
            // Auto-aim while aiming/firing. Pushing the turn stick hard always overrides it.
            if ((aim || fire) && solver.okGoal && Math.abs(gamepad1.right_stick_x) < 0.5) {
                turn = -solver.aimTurnPower(odo); // solver says +left, drive wants +right
            }
            drive.drive(forward, right, turn, odo.heading);

            lights1.show(solver.status);
            lights2.show(solver.status);

            // ---- driver screen ----
            loopMs += 0.1 * (loopTimer.milliseconds() - loopMs);
            loopTimer.reset();
            telemetry.addLine(">>> " + solver.statusText() + " <<<");
            telemetry.addData("Missing", solver.whatsMissing());
            telemetry.addData("Goal", "%.0f in, aim %.1f deg off (ok within %.1f)",
                    solver.distanceIn, Math.toDegrees(solver.headingErrorRad), Math.toDegrees(solver.aimToleranceRad));
            telemetry.addData("Flywheel", "%.0f / %.0f rpm", shooter.getRpm(), shooter.getTargetRpm());
            telemetry.addData("Balls shot", "%d / %d", feeder.getBallsShot(), RobotConfig.BALLS_PER_LOAD);
            telemetry.addData("Intake / Flywheel", "%s / %s", intakeOn ? "ON" : "off", shooterOn ? "ON" : "auto");
            telemetry.addData("Trims", "rpm %+.0f, aim %+.1f deg", solver.rpmTrim, solver.aimTrimDeg);
            telemetry.addData("Moving", "%.0f in/s, turning %.0f deg/s", odo.speed(), odo.turnRateDeg());
            telemetry.addData("Battery", "%.1f V", shooter.getVolts());
            telemetry.addData("Loop", "%.1f ms", loopMs);
            telemetry.update();
        }
        cam.stop();
    }

    private static double deadzone(double v) {
        return Math.abs(v) < 0.05 ? 0 : v;
    }
}
