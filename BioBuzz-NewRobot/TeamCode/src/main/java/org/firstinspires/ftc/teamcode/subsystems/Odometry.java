package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Where the robot is and how fast it's moving, from the goBILDA Pinpoint.
 *
 * Coordinates start at (0, 0) facing 0 when the program is initialized.
 * x = forward from the start, y = left from the start, heading = turned left (radians).
 * Velocity (vx, vy) is in the same x/y directions, in inches per second.
 *
 * It also remembers the last ~0.5 s of positions, so a camera picture (which is a few
 * hundredths of a second old) can be matched with where the robot was when it was taken.
 */
public class Odometry {
    private final GoBildaPinpointDriver pinpoint;

    public double x, y, heading;   // inches, inches, radians
    public double vx, vy, omega;   // inches/sec, inches/sec, radians/sec (turning left = positive)

    private long lastTime;
    private boolean first = true;

    private static final int HISTORY = 64;
    private final long[] histT = new long[HISTORY];
    private final double[] histX = new double[HISTORY];
    private final double[] histY = new double[HISTORY];
    private final double[] histH = new double[HISTORY];
    private int newest = -1;
    private int count = 0;

    public Odometry(HardwareMap hw) {
        pinpoint = hw.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        pinpoint.setOffsets(RobotConfig.ODO_X_POD_OFFSET_MM, RobotConfig.ODO_Y_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                RobotConfig.ODO_X_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                RobotConfig.ODO_Y_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU(); // the robot must sit still for a moment during INIT
    }

    /** Call once per loop. */
    public void update() {
        pinpoint.update();
        long now = System.nanoTime();
        double nx = pinpoint.getPosX(DistanceUnit.INCH);
        double ny = pinpoint.getPosY(DistanceUnit.INCH);
        double nh = pinpoint.getHeading(AngleUnit.RADIANS);
        if (Double.isNaN(nx) || Double.isNaN(ny) || Double.isNaN(nh)) return; // bad read, keep last good values

        if (!first) {
            double dt = (now - lastTime) / 1e9;
            if (dt > 0.0005) {
                // Speed = change in position / time, lightly smoothed so sensor noise doesn't make it jumpy.
                double a = 0.35;
                vx += a * ((nx - x) / dt - vx);
                vy += a * ((ny - y) / dt - vy);
                omega += a * (AngleUnit.normalizeRadians(nh - heading) / dt - omega);
            }
        }
        first = false;
        x = nx;
        y = ny;
        heading = nh;
        lastTime = now;

        newest = (newest + 1) % HISTORY;
        histT[newest] = now;
        histX[newest] = x;
        histY[newest] = y;
        histH[newest] = heading;
        if (count < HISTORY) count++;
    }

    public double speed() {
        return Math.hypot(vx, vy);
    }

    public double turnRateDeg() {
        return Math.toDegrees(omega);
    }

    /** Where the robot was at time t (System.nanoTime). Returns {x, y, heading}. */
    public double[] poseAt(long t) {
        if (count == 0) return new double[]{x, y, heading};
        int i = newest;
        for (int k = 0; k < count; k++) {
            if (histT[i] <= t) {
                int newer = (i + 1) % HISTORY;
                if (k == 0) return new double[]{histX[i], histY[i], histH[i]};
                double span = histT[newer] - histT[i];
                double f = span > 0 ? (t - histT[i]) / span : 0;
                double dh = AngleUnit.normalizeRadians(histH[newer] - histH[i]);
                return new double[]{
                        histX[i] + f * (histX[newer] - histX[i]),
                        histY[i] + f * (histY[newer] - histY[i]),
                        AngleUnit.normalizeRadians(histH[i] + f * dh)};
            }
            i = (i - 1 + HISTORY) % HISTORY;
        }
        int oldest = (newest - count + 1 + HISTORY) % HISTORY;
        return new double[]{histX[oldest], histY[oldest], histH[oldest]};
    }

    public String status() {
        return pinpoint.getDeviceStatus().toString();
    }
}
