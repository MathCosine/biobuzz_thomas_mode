package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * The 4 mecanum wheels.
 * drive(forward, right, turn): each is -1 to 1, like the joysticks.
 */
public class Drivetrain {
    private final DcMotorEx[] motors;          // order: front-left, back-left, front-right, back-right
    private final double[] lastPower = new double[4];
    private double headingOffset = 0;           // for field-centric: the heading that counts as "away from the driver"

    public Drivetrain(HardwareMap hw) {
        motors = new DcMotorEx[]{
                hw.get(DcMotorEx.class, RobotConfig.FRONT_LEFT),
                hw.get(DcMotorEx.class, RobotConfig.BACK_LEFT),
                hw.get(DcMotorEx.class, RobotConfig.FRONT_RIGHT),
                hw.get(DcMotorEx.class, RobotConfig.BACK_RIGHT),
        };
        DcMotorSimple.Direction left = RobotConfig.LEFT_SIDE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        DcMotorSimple.Direction right = RobotConfig.LEFT_SIDE_REVERSED ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE;
        for (int i = 0; i < 4; i++) {
            motors[i].setDirection(i < 2 ? left : right);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setPower(0);
        }
    }

    /**
     * @param forward    +1 = full forward
     * @param right      +1 = full strafe right
     * @param turn       +1 = full turn right (clockwise)
     * @param headingRad robot heading from odometry (only used when FIELD_CENTRIC is on)
     */
    public void drive(double forward, double right, double turn, double headingRad) {
        double x = right;
        double y = forward;
        if (RobotConfig.FIELD_CENTRIC) {
            double h = headingRad - headingOffset;
            double cos = Math.cos(-h), sin = Math.sin(-h);
            double rx = x * cos - y * sin;
            double ry = x * sin + y * cos;
            x = rx;
            y = ry;
        }
        x *= RobotConfig.STRAFE_CORRECTION;
        // If any wheel would need more than 100%, scale all of them down together so the robot keeps its direction.
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(turn), 1.0);
        set(0, (y + x + turn) / d); // front-left
        set(1, (y - x + turn) / d); // back-left
        set(2, (y - x - turn) / d); // front-right
        set(3, (y + x - turn) / d); // back-right
    }

    /** Field-centric: makes the direction the robot faces right now count as "away from the driver". */
    public void resetFieldHeading(double currentHeadingRad) {
        headingOffset = currentHeadingRad;
    }

    public void stop() {
        for (int i = 0; i < 4; i++) set(i, 0);
    }

    /** Runs one wheel alone (used by Hardware Check). index: 0 FL, 1 BL, 2 FR, 3 BR. */
    public void testWheel(int index, double power) {
        for (int i = 0; i < 4; i++) set(i, i == index ? power : 0);
    }

    // Only talks to the motor when the power actually changed. Each motor command takes time, so this keeps loops fast.
    private void set(int i, double power) {
        if (Math.abs(power - lastPower[i]) > 0.002 || (power == 0 && lastPower[i] != 0)) {
            motors[i].setPower(power);
            lastPower[i] = power;
        }
    }
}
