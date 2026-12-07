package org.firstinspires.ftc.teamcode.config;

/*
 * YOUR SHOOTING DATA.
 *
 * EASIEST: run "Tune: Shooter" on the robot and press A to save points.
 * Saved points live on the robot (FIRST/BioBuzz/shot_table.csv) and are used
 * automatically INSTEAD of RPM_TABLE below. The driver screen says which one is in use.
 *
 * Or type rows here by hand:
 *   distance = inches from the shooter to the goal (shown on the driver screen)
 *   rpm      = flywheel speed that scores from there
 * Keep rows in order, smallest distance first. Between two rows the robot blends,
 * e.g. halfway between 60 and 72 inches -> halfway between their RPMs.
 */
public class ShotTable {

    // PLACEHOLDERS: replace with real numbers from testing.
    public static double[][] RPM_TABLE = {
            // inches, rpm
            {  36, 2450 },
            {  48, 2550 },
            {  60, 2650 },
            {  72, 2750 },
            {  84, 2900 },
            {  96, 3050 },
            { 108, 3200 },
            { 120, 3400 },
            { 132, 3600 },
            { 144, 3800 },
    };

    // Seconds the ball is in the air, by distance. Only used for shooting while moving.
    // To measure: film a shot in slow motion, count frames from leaving the robot
    // to reaching the goal, divide by the frame rate (e.g. 240 fps).
    public static double[][] FLIGHT_TIME_TABLE = {
            // inches, seconds   (PLACEHOLDERS)
            {  36, 0.30 },
            {  72, 0.45 },
            { 108, 0.60 },
            { 144, 0.75 },
    };

    // Standing still between these distances = green "LOCKED" light ("all 4 should go in").
    // Set it to the range where your tests made 4 out of 4.
    public static double SWEET_SPOT_MIN_IN = 40;
    public static double SWEET_SPOT_MAX_IN = 110;
}
