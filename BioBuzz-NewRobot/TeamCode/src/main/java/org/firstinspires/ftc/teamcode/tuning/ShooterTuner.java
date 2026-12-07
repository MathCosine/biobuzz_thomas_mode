package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.shooting.ShotSolver;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightVision;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CsvLog;
import org.firstinspires.ftc.teamcode.util.RobotFiles;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * TUNE: SHOOTER. This is where you collect your shooting data. No code editing needed.
 *
 * 1. Drive to a spot. The screen shows the distance to the goal.
 * 2. Change the RPM with the D-pad and shoot until all the balls go in.
 * 3. Press A to SAVE (distance, RPM). It's saved on the robot and TeleOp uses it right away.
 * 4. Move about a foot and repeat. Do the whole range you'll shoot from.
 *
 * It also records the flywheel speed every loop to FIRST/BioBuzz/shooter_<date>.csv,
 * so you can graph what happens to the RPM during a 4-ball volley.
 */
@TeleOp(name = "Tune: Shooter (find RPM)", group = "Tuning")
public class ShooterTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Drivetrain drive = new Drivetrain(hardwareMap);
        Odometry odo = new Odometry(hardwareMap);
        LimelightVision cam = new LimelightVision(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        ShotSolver solver = new ShotSolver();

        List<double[]> points = new ArrayList<>();
        double[][] saved = RobotFiles.readTable(RobotFiles.SHOT_TABLE);
        if (saved != null) Collections.addAll(points, saved);

        Alliance alliance = Alliance.BLUE;
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed()) alliance = Alliance.RED;
            telemetry.addLine("TUNE: SHOOTER");
            telemetry.addData("Goal", "%s (press X = blue, B = red)", alliance);
            telemetry.addData("Saved points on robot", points.size());
            telemetry.addLine("");
            telemetry.addLine("Sticks: drive (half speed)   Left trigger: auto-aim");
            telemetry.addLine("D-pad up/down: RPM +/-50   D-pad right/left: +/-10");
            telemetry.addLine("Left stick button: jump to the table's RPM for here");
            telemetry.addLine("Right trigger: fire volley (waits for speed)   Y: fire one");
            telemetry.addLine("A: SAVE point   B: delete nearest point   BACK x2: erase all");
            telemetry.addLine("Left bumper: intake (hold)   X: reset ball count   Right bumper: flywheel on/off");
            telemetry.update();
        }
        if (isStopRequested()) {
            cam.stop();
            return;
        }
        int goalTag = alliance.goalTag();

        CsvLog log = new CsvLog("shooter", "time_s,target_rpm,rpm,power,volts,balls_shot,feeding");
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime eraseTimer = new ElapsedTime();
        boolean eraseArmed = false;
        double rpm = RobotConfig.SHOOTER_FALLBACK_RPM;
        boolean spinning = true;
        String message = log.isWorking() ? "Logging to " + log.fileName : "(could not open log file)";

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            odo.update();
            cam.update(goalTag);
            solver.update(odo, cam, shooter);

            // ---- RPM controls ----
            if (gamepad1.dpadUpWasPressed()) rpm += 50;
            if (gamepad1.dpadDownWasPressed()) rpm -= 50;
            if (gamepad1.dpadRightWasPressed()) rpm += 10;
            if (gamepad1.dpadLeftWasPressed()) rpm -= 10;
            if (gamepad1.leftStickButtonWasPressed() && solver.okGoal) {
                rpm = Math.round(solver.tableRpm(solver.realDistanceIn) / 10.0) * 10;
            }
            rpm = Math.max(0, Math.min(rpm, RobotConfig.SHOOTER_MAX_RPM));
            if (gamepad1.rightBumperWasPressed()) spinning = !spinning;
            shooter.setTargetRpm(spinning ? rpm : 0);
            shooter.update();

            // ---- firing ----
            if (gamepad1.xWasPressed()) feeder.resetCount();
            if (gamepad1.yWasPressed()) {
                if (feeder.isEmpty()) feeder.resetCount();
                feeder.fireNext();
            }
            boolean fire = gamepad1.right_trigger > 0.3;
            if (fire && !feeder.isEmpty() && shooter.atSpeed()) feeder.fireNext();
            feeder.update(fire || feeder.isBusy());
            intake.setPower(gamepad1.left_bumper ? RobotConfig.INTAKE_POWER : 0);

            // ---- saving data ----
            if (gamepad1.aWasPressed()) {
                if (!solver.okGoal) {
                    message = "Not saved: can't see the goal";
                } else {
                    double d = Math.round(solver.realDistanceIn * 10) / 10.0;
                    removeNear(points, d, 2.0); // replace a point at (almost) the same distance
                    points.add(new double[]{d, rpm});
                    message = save(points, solver) ? String.format("Saved: %.0f in -> %.0f rpm", d, rpm) : "SAVE FAILED";
                }
            }
            if (gamepad1.bWasPressed() && !points.isEmpty() && solver.okGoal) {
                double[] gone = removeNear(points, solver.realDistanceIn, 1e9);
                if (points.isEmpty()) {
                    RobotFiles.delete(RobotFiles.SHOT_TABLE);
                    solver.reloadTables();
                } else {
                    save(points, solver);
                }
                message = gone == null ? "nothing deleted" : String.format("Deleted %.0f in -> %.0f rpm", gone[0], gone[1]);
            }
            if (gamepad1.backWasPressed()) {
                if (eraseArmed && eraseTimer.seconds() < 2) {
                    points.clear();
                    RobotFiles.delete(RobotFiles.SHOT_TABLE);
                    solver.reloadTables();
                    eraseArmed = false;
                    message = "All saved points erased. Using ShotTable.java";
                } else {
                    eraseArmed = true;
                    eraseTimer.reset();
                    message = "Press BACK again within 2 s to ERASE ALL points";
                }
            }

            // ---- driving (half speed) + optional auto-aim ----
            double turn = gamepad1.right_stick_x * 0.5;
            if (gamepad1.left_trigger > 0.3 && solver.okGoal) turn = -solver.aimTurnPower(odo);
            drive.drive(-gamepad1.left_stick_y * 0.5, gamepad1.left_stick_x * 0.5, turn, odo.heading);

            log.row(clock.seconds(), shooter.getTargetRpm(), shooter.getRpm(), shooter.getPower(),
                    shooter.getVolts(), feeder.getBallsShot(), feeder.isBusy() ? 1 : 0);

            // ---- screen ----
            telemetry.addLine(message);
            telemetry.addData("Distance", solver.okGoal ? String.format("%.1f in", solver.realDistanceIn) : "can't see goal");
            telemetry.addData("Aim", "%.1f deg off", Math.toDegrees(solver.headingErrorRad));
            telemetry.addData("RPM", "target %.0f   actual %.0f   %s", rpm, shooter.getRpm(), shooter.atSpeed() ? "AT SPEED" : "");
            if (solver.okGoal) telemetry.addData("Table says", "%.0f rpm for here", solver.tableRpm(solver.realDistanceIn));
            telemetry.addData("Power / battery", "%.2f / %.1f V", shooter.getPower(), shooter.getVolts());
            telemetry.addData("Balls shot", "%d / %d", feeder.getBallsShot(), RobotConfig.BALLS_PER_LOAD);
            telemetry.addLine("--- saved points (" + points.size() + ") ---");
            for (double[] p : sorted(points)) telemetry.addLine(String.format("%5.0f in  ->  %5.0f rpm", p[0], p[1]));
            telemetry.update();
        }
        log.close();
        cam.stop();
    }

    private static boolean save(List<double[]> points, ShotSolver solver) {
        boolean ok = RobotFiles.writeTable(RobotFiles.SHOT_TABLE, "distance_in,rpm", sorted(points));
        solver.reloadTables();
        return ok;
    }

    /** Removes and returns the point closest to distance d, if it's within maxGap inches. */
    private static double[] removeNear(List<double[]> points, double d, double maxGap) {
        int best = -1;
        for (int i = 0; i < points.size(); i++) {
            double gap = Math.abs(points.get(i)[0] - d);
            if (gap <= maxGap && (best < 0 || gap < Math.abs(points.get(best)[0] - d))) best = i;
        }
        return best < 0 ? null : points.remove(best);
    }

    private static List<double[]> sorted(List<double[]> points) {
        List<double[]> copy = new ArrayList<>(points);
        Collections.sort(copy, new Comparator<double[]>() {
            @Override
            public int compare(double[] a, double[] b) {
                return Double.compare(a[0], b[0]);
            }
        });
        return copy;
    }
}
