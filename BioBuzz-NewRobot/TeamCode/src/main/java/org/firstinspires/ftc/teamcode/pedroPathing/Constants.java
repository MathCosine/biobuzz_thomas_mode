package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/*
 * Pedro Pathing settings (used by autonomous only).
 * Most of these get filled in by running the "Tuning" program (group: Pedro Pathing).
 * Guide: https://pedropathing.com  -> Tuning.
 */
public class Constants {
    // TODO: weigh the robot and put its mass in KILOGRAMS here, then run the Pedro tuners.
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(5);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pinpointLocalizer(localizerConstants)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .build();
    }

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName(RobotConfig.FRONT_RIGHT)
            .rightRearMotorName(RobotConfig.BACK_RIGHT)
            .leftRearMotorName(RobotConfig.BACK_LEFT)
            .leftFrontMotorName(RobotConfig.FRONT_LEFT)
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD);

    // FIXED: the old file had -67 and -168 (millimeters) but said INCH, which told Pedro the
    // pods were 67 and 168 INCHES from the center. Now converted to inches.
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(RobotConfig.ODO_X_POD_OFFSET_MM / 25.4)  // -67 mm  = -2.64 in
            .strafePodX(RobotConfig.ODO_Y_POD_OFFSET_MM / 25.4)   // -168 mm = -6.61 in
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName(RobotConfig.PINPOINT)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);
}
