package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

/*
 * ROBOT SETTINGS: every number the robot uses lives in this file.
 *
 * Two ways to change a value:
 *   1. Edit it here, then re-deploy (green Run button in Android Studio).
 *   2. LIVE, while the robot is running: join the robot's Wi-Fi, open
 *      http://192.168.43.1:8001 (Panels) -> Configurables -> RobotConfig.
 *      Live changes are forgotten when the robot restarts, so copy good values back here.
 *
 * Shooting data (distance -> RPM) is NOT here. It's in ShotTable.java,
 * or saved on the robot by the "Tune: Shooter" program.
 *
 * Values marked GUESS or MEASURE: check them on the real robot. See START_HERE.md.
 */
@Configurable
public class RobotConfig {

    // ======================= HARDWARE NAMES =======================
    // Must match the robot configuration on the Driver Station exactly.
    public static final String FRONT_LEFT = "fl";
    public static final String FRONT_RIGHT = "fr";
    public static final String BACK_LEFT = "rl";
    public static final String BACK_RIGHT = "rr";
    public static final String SHOOTER = "shootMotor";
    public static final String INTAKE_R = "intakeMotorR";
    public static final String INTAKE_G = "intakeMotorG";
    public static final String KICKER = "kicker";
    public static final String GATE = "pollenGate";
    public static final String LAST_POLLEN = "lastPollen";
    public static final String PINPOINT = "odo";
    public static final String LIMELIGHT = "limelight-camera";

    // ======================= DRIVING =======================
    public static boolean FIELD_CENTRIC = false;     // true: stick "up" always drives away from the driver. BACK button re-zeroes it.
    public static double SLOW_MODE_SCALE = 0.35;     // speed while holding the right bumper
    public static double STRAFE_CORRECTION = 1.1;    // mecanum strafes slower than it drives forward; this makes up for it
    public static boolean LEFT_SIDE_REVERSED = true; // flip if the robot spins in place when you push the stick forward

    // ======================= ODOMETRY (goBILDA Pinpoint) =======================
    // Same numbers as your old Robot.java. MEASURE to be sure.
    public static double ODO_X_POD_OFFSET_MM = -67;  // forward-facing pod: how far LEFT of robot center (right side = negative)
    public static double ODO_Y_POD_OFFSET_MM = -168; // sideways pod: how far FORWARD of robot center (behind = negative)
    public static boolean ODO_X_REVERSED = false;    // flip if X goes DOWN when you push the robot forward
    public static boolean ODO_Y_REVERSED = false;    // flip if Y goes DOWN when you push the robot left

    // ======================= SHOOTER FLYWHEEL =======================
    // "RPM" everywhere means motor RPM, the same number your old ShooterTest showed.
    public static double SHOOTER_TICKS_PER_REV = 28;  // goBILDA 6000 RPM motor
    public static boolean SHOOTER_REVERSED = true;    // your old code spun it with a negative speed
    // Speed control. Run "Tune: Flywheel Calibrate" to measure kV and kS for YOUR robot.
    public static double SHOOTER_kV = 0.0020;   // volts needed per RPM (12 V / 6000 RPM motor = 0.002)
    public static double SHOOTER_kS = 0.20;     // volts needed just to overcome friction
    public static double SHOOTER_kP = 0.0006;   // extra power for each RPM it's below target
    public static double SHOOTER_BOOST_RPM = 120;  // more than this many RPM too slow -> full power until it recovers (fixes the weak 4th ball)
    public static double SHOOTER_READY_TOLERANCE_RPM = 50;  // "at speed" means within this many RPM of the target...
    public static double SHOOTER_READY_TIME_SEC = 0.05;     // ...for at least this long
    public static double SHOOTER_IDLE_RPM = 0;        // speed when not shooting. Higher = faster spin-up, but uses battery.
    public static double SHOOTER_FALLBACK_RPM = 2700; // used when the goal has never been seen
    public static double SHOOTER_MAX_RPM = 5600;

    // ======================= FEEDER SERVOS =======================
    // Positions copied from your old ShooterTest. Fine-tune with "Tune: Servo Positions".
    public static double KICKER_REST = 0.05;
    public static double KICKER_FIRE = 0.40;
    public static double GATE_OPEN = 0.20;
    public static double GATE_CLOSED = 0.075;
    public static double LAST_REST = 0.40;
    public static double LAST_FIRE = 0.00;

    // ======================= FIRING RECIPE (GUESS: check this first!) =======================
    // Balls 1 to 3: kicker pushes, then pulls back.
    // Last ball: the lastPollen servo pushes, then pulls back (then the kicker too, if LAST_BALL_ALSO_USES_KICKER).
    public static int BALLS_PER_LOAD = 4;
    public static double KICK_PUSH_SEC = 0.15;    // how long the kicker stays pushed out
    public static double KICK_RETURN_SEC = 0.20;  // wait after pulling back, so the next ball can settle
    public static double LAST_PUSH_SEC = 0.20;
    public static double LAST_RETURN_SEC = 0.20;
    public static boolean LAST_BALL_ALSO_USES_KICKER = false;
    public static boolean GATE_CLOSED_WHEN_NOT_SHOOTING = false; // old code left the gate open all the time
    public static double INTAKE_POWER_WHILE_SHOOTING = 0.0;      // set above 0 if the intake has to push balls toward the shooter

    // ======================= INTAKE =======================
    public static double INTAKE_POWER = 1.0;
    public static boolean INTAKE_R_REVERSED = true;   // old code: R ran at -power, G at +power
    public static boolean INTAKE_G_REVERSED = false;

    // ======================= CAMERA (Limelight) =======================
    public static int LIMELIGHT_PIPELINE = 4;  // your old code used pipeline 4 (all tags)
    public static int BLUE_GOAL_TAG = 20;      // CHECK these IDs against this season's game manual
    public static int RED_GOAL_TAG = 24;
    public static int MOTIF_TAG_MIN = 21;
    public static int MOTIF_TAG_MAX = 23;
    // Where the camera sits, measured from the center of the robot (inches). MEASURE.
    public static double CAMERA_FORWARD_IN = 6.0;
    public static double CAMERA_LEFT_IN = 0.0;      // right of center = negative
    public static double CAMERA_YAW_DEG = 0.0;      // camera turned left = positive
    public static double CAMERA_HEIGHT_IN = 10.0;   // lens height above the floor
    public static double GOAL_TAG_HEIGHT_IN = 30.0; // center of the goal AprilTag above the floor

    // ======================= AIMING =======================
    public static double SHOOTER_FORWARD_IN = 0.0;  // where the ball leaves the robot, from robot center
    public static double SHOOTER_LEFT_IN = 0.0;
    public static double AIM_TRIM_DEG = 0.0;        // shots always miss right? make this more positive (aims left)
    public static double AIM_kP = 1.4;              // turn power per radian of aim error
    public static double AIM_kD = 0.10;             // calms the turn down so it doesn't overshoot
    public static double AIM_kS = 0.06;             // smallest turn power that actually moves the robot
    public static double AIM_MAX_POWER = 0.7;

    // ======================= "READY TO SHOOT" RULES =======================
    public static double GOAL_AIM_WINDOW_IN = 5.0;       // how far left/right of goal center a ball can land and still go in
    public static double MIN_AIM_TOLERANCE_DEG = 1.0;
    public static double GOAL_MEMORY_SEC = 3.0;          // keep trusting the remembered goal this long after the camera loses it
    public static double STILL_SPEED_IN_PER_SEC = 3.0;   // slower than this = "standing still"
    public static double MAX_TURN_RATE_DEG_PER_SEC = 30; // spinning faster than this flings the ball sideways
    public static boolean MOVING_SHOTS_ENABLED = true;   // false = only shoot when standing still
    public static double MAX_MOVING_SHOT_SPEED_IN_PER_SEC = 30;
    public static double LAUNCH_DELAY_SEC = 0.10;        // time from "fire" until the ball actually leaves
    public static double VISION_MAX_TURN_RATE_DEG_PER_SEC = 120; // camera is ignored when spinning faster (blurry)
    public static double GOAL_FILTER = 0.3;              // 0 to 1: how quickly the goal estimate follows new camera readings

    // ======================= DRIVER BUTTONS =======================
    public static double RPM_TRIM_STEP = 25;        // D-pad up/down
    public static double AIM_TRIM_STEP_DEG = 0.5;   // D-pad left/right
    public static boolean RUMBLE_WHEN_READY = true;

    // ======================= AUTONOMOUS (Pedro Pathing, field inches 0-144) =======================
    // MEASURE these on the field. Heading in degrees (0 = facing +X).
    public static double BLUE_START_X = 56, BLUE_START_Y = 8, BLUE_START_H = 90;
    public static double BLUE_SHOOT_X = 60, BLUE_SHOOT_Y = 84, BLUE_SHOOT_H = 135;
    public static double BLUE_PARK_X = 40, BLUE_PARK_Y = 60, BLUE_PARK_H = 90;
    public static double RED_START_X = 88, RED_START_Y = 8, RED_START_H = 90;
    public static double RED_SHOOT_X = 84, RED_SHOOT_Y = 84, RED_SHOOT_H = 45;
    public static double RED_PARK_X = 104, RED_PARK_Y = 60, RED_PARK_H = 90;
    public static double AUTO_SHOOT_RPM = 2900;     // used if the camera can't see the goal in auto
    public static double AUTO_SHOOT_TIMEOUT_SEC = 6.0;
}
