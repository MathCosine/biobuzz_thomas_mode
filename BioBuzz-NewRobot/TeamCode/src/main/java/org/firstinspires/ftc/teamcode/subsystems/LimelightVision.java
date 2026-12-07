package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * The Limelight camera. Each loop it looks for our goal's AprilTag and works out
 * where the goal is compared to the robot center:
 *   goalForwardIn = inches in front of the robot center
 *   goalLeftIn    = inches to the left of the robot center
 * It also notes when the picture was taken, so it can be matched with odometry.
 */
public class LimelightVision {
    private final Limelight3A limelight;

    public boolean goalVisible = false;
    public double goalForwardIn, goalLeftIn;
    public double cameraDistanceIn;   // straight-line floor distance from camera to the tag
    public double txDeg;              // how far left/right the tag is in the picture
    public long captureTimeNanos;
    public int tagsSeen = 0;
    public int motifTag = -1;         // last motif tag seen (21-23 by default), -1 = none yet
    public String problem = "";

    public LimelightVision(HardwareMap hw) {
        limelight = hw.get(Limelight3A.class, RobotConfig.LIMELIGHT);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(RobotConfig.LIMELIGHT_PIPELINE);
        limelight.start();
    }

    /** Call once per loop. goalTag = the AprilTag ID of our alliance's goal. */
    public void update(int goalTag) {
        goalVisible = false;
        tagsSeen = 0;
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            problem = limelight.isConnected() ? "no data yet" : "Limelight not connected";
            return;
        }
        if (!result.isValid()) {
            problem = "no tags in view";
            return;
        }
        if (result.getStaleness() > 150) { // picture is too old to trust (milliseconds)
            problem = "data is stale";
            return;
        }
        problem = "";
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            tagsSeen++;
            int id = tag.getFiducialId();
            if (id >= RobotConfig.MOTIF_TAG_MIN && id <= RobotConfig.MOTIF_TAG_MAX) motifTag = id;
            if (id != goalTag) continue;

            double straight = straightDistanceIn(tag.getTargetPoseCameraSpace());
            if (straight < 1) {
                problem = "no 3D data: turn on 3D in the Limelight pipeline";
                continue;
            }
            // The camera measures a slanted distance (the tag is higher than the camera).
            // Pythagoras turns it into a flat, along-the-floor distance.
            double dh = RobotConfig.GOAL_TAG_HEIGHT_IN - RobotConfig.CAMERA_HEIGHT_IN;
            double flatSq = straight * straight - dh * dh;
            double flat = flatSq > 1 ? Math.sqrt(flatSq) : straight;

            txDeg = tag.getTargetXDegreesNoCrosshair();       // + means the tag is to the RIGHT in the picture
            double bearing = Math.toRadians(RobotConfig.CAMERA_YAW_DEG - txDeg); // + means LEFT of robot-forward
            cameraDistanceIn = flat;
            goalForwardIn = RobotConfig.CAMERA_FORWARD_IN + flat * Math.cos(bearing);
            goalLeftIn = RobotConfig.CAMERA_LEFT_IN + flat * Math.sin(bearing);

            double ageMs = result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness();
            captureTimeNanos = System.nanoTime() - (long) (ageMs * 1e6);
            goalVisible = true;
            break;
        }
        if (!goalVisible && problem.isEmpty()) problem = "goal tag " + goalTag + " not in view";
    }

    public boolean isConnected() {
        return limelight.isConnected();
    }

    public void stop() {
        limelight.stop();
    }

    private static double straightDistanceIn(Pose3D pose) {
        if (pose == null || pose.getPosition() == null) return 0;
        Position p = pose.getPosition();
        double x = p.x, y = p.y, z = p.z;
        // Limelight reports meters. Convert to inches.
        double scale = (p.unit == null || p.unit == DistanceUnit.METER) ? 39.3701 : DistanceUnit.INCH.fromUnit(p.unit, 1.0);
        return Math.sqrt(x * x + y * y + z * z) * scale;
    }
}
