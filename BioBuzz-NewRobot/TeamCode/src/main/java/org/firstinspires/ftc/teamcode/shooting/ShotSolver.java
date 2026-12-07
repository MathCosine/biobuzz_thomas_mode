package org.firstinspires.ftc.teamcode.shooting;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.LimelightVision;
import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.InterpTable;
import org.firstinspires.ftc.teamcode.util.RobotFiles;

import java.util.Locale;

/**
 * THE BRAIN. Every loop it answers: where is the goal, what RPM do we need,
 * which way should we face, and is it safe to shoot right now?
 *
 * 1. GOAL MEMORY. When the camera sees the goal tag, we turn that into a goal position on the
 *    odometry "map". After that, odometry alone knows where the goal is, even if the camera
 *    loses the tag for a moment (turning, a robot in the way). Each new camera reading nudges it.
 *
 * 2. SHOOTING ON THE MOVE. A ball keeps the robot's speed when it leaves. So if we're driving
 *    left, the ball drifts left. Fix: aim at a "virtual goal" = real goal minus
 *    (robot velocity x time the ball is in the air). Aim there and use the RPM for that distance.
 *
 * 3. READY CHECK. All of these must be true:
 *    goal known recently / distance is inside the shot table / aimed well enough /
 *    not spinning / not driving too fast / flywheel at the right speed.
 *    The driver screen lists whichever ones are failing.
 */
public class ShotSolver {

    public enum Status { NO_GOAL, NOT_READY, READY, LOCKED }

    private InterpTable rpmTable;
    private InterpTable flightTable;
    public String tableSource = "";

    // Goal position on the odometry map (inches).
    private double goalX, goalY;
    private boolean goalKnown = false;
    private long lastSeenNanos = 0;

    // Driver adjustments (D-pad).
    public double rpmTrim = 0;
    public double aimTrimDeg = 0;

    // ---------- results, updated every loop ----------
    public Status status = Status.NO_GOAL;
    public double distanceIn;        // shooter to the (virtual) goal: the number the shot table uses
    public double realDistanceIn;    // shooter to the real goal, ignoring motion
    public double targetRpm;
    public double headingErrorRad;   // + means we need to turn LEFT
    public double aimToleranceRad;
    public double goalAgeSec = Double.POSITIVE_INFINITY;
    public boolean okGoal, okRange, okAim, okSteady, okSpeed, okWheel;
    public boolean ready;

    public ShotSolver() {
        reloadTables();
    }

    /** Loads the shot table: the robot file from "Tune: Shooter" if it exists, otherwise ShotTable.java. */
    public void reloadTables() {
        double[][] saved = RobotFiles.readTable(RobotFiles.SHOT_TABLE);
        if (saved != null) {
            rpmTable = new InterpTable(saved);
            tableSource = "robot file (" + saved.length + " points from Tune: Shooter)";
        } else {
            rpmTable = new InterpTable(ShotTable.RPM_TABLE);
            tableSource = "ShotTable.java (" + ShotTable.RPM_TABLE.length + " points)";
        }
        flightTable = new InterpTable(ShotTable.FLIGHT_TIME_TABLE);
    }

    /** Forget the goal (e.g. odometry was reset). */
    public void forgetGoal() {
        goalKnown = false;
    }

    public void update(Odometry odo, LimelightVision cam, Shooter shooter) {
        long now = System.nanoTime();

        // ---- 1. Learn / refresh where the goal is ----
        if (cam.goalVisible && Math.abs(odo.turnRateDeg()) < RobotConfig.VISION_MAX_TURN_RATE_DEG_PER_SEC) {
            double[] p = odo.poseAt(cam.captureTimeNanos); // where we were when the picture was taken
            double c = Math.cos(p[2]), s = Math.sin(p[2]);
            double mx = p[0] + c * cam.goalForwardIn - s * cam.goalLeftIn;
            double my = p[1] + s * cam.goalForwardIn + c * cam.goalLeftIn;
            if (!goalKnown || Math.hypot(mx - goalX, my - goalY) > 24) {
                goalX = mx; // first sighting, or a big jump: just take it
                goalY = my;
            } else {
                double a = RobotConfig.GOAL_FILTER;
                goalX += a * (mx - goalX);
                goalY += a * (my - goalY);
            }
            goalKnown = true;
            lastSeenNanos = now;
        }
        goalAgeSec = goalKnown ? (now - lastSeenNanos) / 1e9 : Double.POSITIVE_INFINITY;
        okGoal = goalKnown && goalAgeSec <= RobotConfig.GOAL_MEMORY_SEC;

        // ---- 2. Where will the shooter be when the ball actually leaves? ----
        double h = odo.heading;
        double rx = odo.x + odo.vx * RobotConfig.LAUNCH_DELAY_SEC;
        double ry = odo.y + odo.vy * RobotConfig.LAUNCH_DELAY_SEC;
        double sx = rx + Math.cos(h) * RobotConfig.SHOOTER_FORWARD_IN - Math.sin(h) * RobotConfig.SHOOTER_LEFT_IN;
        double sy = ry + Math.sin(h) * RobotConfig.SHOOTER_FORWARD_IN + Math.cos(h) * RobotConfig.SHOOTER_LEFT_IN;

        if (!goalKnown) {
            distanceIn = realDistanceIn = 0;
            targetRpm = RobotConfig.SHOOTER_FALLBACK_RPM + rpmTrim;
            headingErrorRad = 0;
            okRange = okAim = false;
        } else {
            realDistanceIn = Math.hypot(goalX - sx, goalY - sy);

            // ---- 3. Virtual goal for moving shots (repeat 3 times, each guess improves the next) ----
            double vgx = goalX, vgy = goalY;
            if (RobotConfig.MOVING_SHOTS_ENABLED) {
                for (int i = 0; i < 3; i++) {
                    double t = flightTable.get(Math.hypot(vgx - sx, vgy - sy));
                    vgx = goalX - odo.vx * t;
                    vgy = goalY - odo.vy * t;
                }
            }
            distanceIn = Math.hypot(vgx - sx, vgy - sy);
            targetRpm = rpmTable.get(distanceIn) + rpmTrim;

            double aimHeading = Math.atan2(vgy - sy, vgx - sx) + Math.toRadians(RobotConfig.AIM_TRIM_DEG + aimTrimDeg);
            headingErrorRad = AngleUnit.normalizeRadians(aimHeading - h);
            aimToleranceRad = Math.max(Math.atan2(RobotConfig.GOAL_AIM_WINDOW_IN, Math.max(distanceIn, 1)),
                    Math.toRadians(RobotConfig.MIN_AIM_TOLERANCE_DEG));

            okRange = distanceIn >= rpmTable.minX() - 6 && distanceIn <= rpmTable.maxX() + 6;
            okAim = Math.abs(headingErrorRad) <= aimToleranceRad;
        }

        // ---- 4. Is it safe to shoot? ----
        double speed = odo.speed();
        okSteady = Math.abs(odo.turnRateDeg()) <= RobotConfig.MAX_TURN_RATE_DEG_PER_SEC;
        okSpeed = speed <= (RobotConfig.MOVING_SHOTS_ENABLED ? RobotConfig.MAX_MOVING_SHOT_SPEED_IN_PER_SEC
                : RobotConfig.STILL_SPEED_IN_PER_SEC);
        okWheel = shooter.atSpeed();
        ready = okGoal && okRange && okAim && okSteady && okSpeed && okWheel;

        boolean still = speed <= RobotConfig.STILL_SPEED_IN_PER_SEC;
        boolean sweetSpot = distanceIn >= ShotTable.SWEET_SPOT_MIN_IN && distanceIn <= ShotTable.SWEET_SPOT_MAX_IN;
        if (!okGoal) status = Status.NO_GOAL;
        else if (!ready) status = Status.NOT_READY;
        else if (still && sweetSpot) status = Status.LOCKED;
        else status = Status.READY;
    }

    /**
     * Turn power to face the (virtual) goal. Positive = turn LEFT.
     * Returns 0 if we don't know where the goal is.
     */
    public double aimTurnPower(Odometry odo) {
        if (!okGoal) return 0;
        double err = headingErrorRad;
        double p = RobotConfig.AIM_kP * err - RobotConfig.AIM_kD * odo.omega;
        if (Math.abs(err) > aimToleranceRad * 0.5) p += Math.signum(err) * RobotConfig.AIM_kS;
        return Math.max(-RobotConfig.AIM_MAX_POWER, Math.min(RobotConfig.AIM_MAX_POWER, p));
    }

    /** RPM the shot table suggests for a given distance (used by Tune: Shooter). */
    public double tableRpm(double distance) {
        return rpmTable.get(distance);
    }

    /** One short line listing what's stopping a shot, for the driver screen. */
    public String whatsMissing() {
        if (ready) return "nothing - good to shoot";
        StringBuilder sb = new StringBuilder();
        if (!okGoal) sb.append("see goal, ");
        if (goalKnown && !okRange) sb.append(String.format(Locale.US, "distance %.0f in outside table, ", distanceIn));
        if (goalKnown && !okAim) sb.append(String.format(Locale.US, "aim (%.1f deg off), ", Math.toDegrees(headingErrorRad)));
        if (!okSteady) sb.append("stop spinning, ");
        if (!okSpeed) sb.append("slow down, ");
        if (!okWheel) sb.append("flywheel speed, ");
        String out = sb.toString();
        return out.endsWith(", ") ? out.substring(0, out.length() - 2) : out;
    }

    public String statusText() {
        switch (status) {
            case LOCKED: return "LOCKED - all " + RobotConfig.BALLS_PER_LOAD + " should go in";
            case READY: return "READY - ok to shoot";
            case NOT_READY: return "NOT READY";
            default: return "NO GOAL - point camera at goal tag";
        }
    }
}
