package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * The flywheel. Holds a target RPM using our own speed control, run every loop:
 *
 *   power = (kS + kV * targetRPM) / batteryVolts     "how much it normally needs" (adjusts for battery)
 *         + kP * (targetRPM - measuredRPM)             "a bit extra if it's slow"
 *   and if it's more than BOOST_RPM too slow: full power until it catches up.
 *
 * The boost is what fixes the weak 4th ball: after each shot the wheel slows down, and full
 * power gets it back to speed as fast as the motor physically can. The "fire when ready"
 * button also waits until the wheel is back at speed before releasing the next ball.
 */
public class Shooter {
    private final DcMotorEx motor;
    private final VoltageSensor battery;
    private final ElapsedTime inToleranceTimer = new ElapsedTime();

    private double targetRpm = 0;
    private double rpm = 0;
    private double power = 0;
    private double lastPower = -1;
    private double volts = 12.5;
    private boolean inTolerance = false;
    private int loops = 0;

    public Shooter(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, RobotConfig.SHOOTER);
        motor.setDirection(RobotConfig.SHOOTER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // we do the speed control ourselves
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, easier on the gears
        battery = hw.voltageSensor.iterator().next();
        readVoltage();
    }

    public void setTargetRpm(double target) {
        targetRpm = Math.max(0, Math.min(target, RobotConfig.SHOOTER_MAX_RPM));
    }

    /** Call once per loop, after clearing the bulk cache. */
    public void update() {
        rpm = motor.getVelocity() * 60.0 / RobotConfig.SHOOTER_TICKS_PER_REV;
        if (++loops % 10 == 0) readVoltage(); // reading the battery is slow, so only every 10th loop

        if (targetRpm <= 0) {
            power = 0;
        } else {
            double error = targetRpm - rpm;
            double feedforward = (RobotConfig.SHOOTER_kS + RobotConfig.SHOOTER_kV * targetRpm) / volts;
            power = feedforward + RobotConfig.SHOOTER_kP * error;
            if (error > RobotConfig.SHOOTER_BOOST_RPM) power = 1.0;
            power = Math.max(0, Math.min(1, power)); // never brake the flywheel, it just wastes energy
        }
        if (Math.abs(power - lastPower) > 0.001) {
            motor.setPower(power);
            lastPower = power;
        }

        boolean nowIn = targetRpm > 0 && Math.abs(targetRpm - rpm) <= RobotConfig.SHOOTER_READY_TOLERANCE_RPM;
        if (nowIn && !inTolerance) inToleranceTimer.reset();
        inTolerance = nowIn;
    }

    /** True when the wheel has been within tolerance of the target for a moment. */
    public boolean atSpeed() {
        return inTolerance && inToleranceTimer.seconds() >= RobotConfig.SHOOTER_READY_TIME_SEC;
    }

    public double getRpm() { return rpm; }
    public double getTargetRpm() { return targetRpm; }
    public double getPower() { return power; }
    public double getVolts() { return volts; }

    /** Direct power, ignoring speed control. Used only by the calibration program. */
    public void setRawPower(double p) {
        targetRpm = 0;
        motor.setPower(p);
        lastPower = p;
    }

    /** Reads RPM without running speed control. Used only by the calibration program. */
    public double readRpmOnly() {
        rpm = motor.getVelocity() * 60.0 / RobotConfig.SHOOTER_TICKS_PER_REV;
        return rpm;
    }

    public double readVoltage() {
        double v = battery.getVoltage();
        if (v > 6) volts = v; // ignore glitchy readings
        return volts;
    }
}
