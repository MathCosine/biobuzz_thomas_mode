package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

/**
 * TUNE: FLYWHEEL CALIBRATE. Measures SHOOTER_kV and SHOOTER_kS for you (about 20 seconds).
 *
 * It runs the flywheel at 5 power levels, measures the speed at each, and finds the line
 * "volts needed = kS + kV x RPM". Type the two numbers it shows into RobotConfig.java.
 * Remove all balls first. Keep hands away from the flywheel.
 */
@TeleOp(name = "Tune: Flywheel Calibrate (kV kS)", group = "Tuning")
public class FlywheelCalibrate extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.setMsTransmissionInterval(100);
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        Shooter shooter = new Shooter(hardwareMap);

        telemetry.addLine("FLYWHEEL CALIBRATE");
        telemetry.addLine("Take out all balls. Flywheel will spin up to 85% for ~20 s.");
        telemetry.addLine("Press START when ready.");
        telemetry.update();
        waitForStart();

        double[] powers = {0.25, 0.40, 0.55, 0.70, 0.85};
        double[] rpms = new double[powers.length];
        double[] volts = new double[powers.length];
        ElapsedTime timer = new ElapsedTime();

        for (int i = 0; i < powers.length && opModeIsActive(); i++) {
            shooter.setRawPower(powers[i]);
            timer.reset();
            double rpmSum = 0, voltSum = 0;
            int n = 0;
            while (opModeIsActive() && timer.seconds() < 3.0) {
                for (LynxModule hub : hubs) hub.clearBulkCache();
                double r = shooter.readRpmOnly();
                if (timer.seconds() > 2.0) { // first 2 s: let it settle. Last 1 s: average.
                    rpmSum += r;
                    voltSum += shooter.readVoltage();
                    n++;
                }
                telemetry.addData("Step", "%d of %d: power %.2f", i + 1, powers.length, powers[i]);
                telemetry.addData("RPM", "%.0f", r);
                telemetry.update();
            }
            if (n > 0) {
                rpms[i] = rpmSum / n;
                volts[i] = powers[i] * (voltSum / n); // volts actually sent to the motor
            }
        }
        shooter.setRawPower(0);
        if (!opModeIsActive()) return;

        // Best straight line through the points (least squares): volts = kS + kV * rpm
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        int m = powers.length;
        for (int i = 0; i < m; i++) {
            sx += rpms[i];
            sy += volts[i];
            sxx += rpms[i] * rpms[i];
            sxy += rpms[i] * volts[i];
        }
        double denom = m * sxx - sx * sx;
        double kV = denom != 0 ? (m * sxy - sx * sy) / denom : 0;
        double kS = (sy - kV * sx) / m;

        while (opModeIsActive()) {
            telemetry.addLine("DONE. Put these in RobotConfig.java:");
            telemetry.addData("SHOOTER_kV", "%.6f", kV);
            telemetry.addData("SHOOTER_kS", "%.3f", kS);
            if (rpms[m - 1] < 0) telemetry.addLine("RPM was NEGATIVE: flip SHOOTER_REVERSED in RobotConfig and run again.");
            if (kS < 0) telemetry.addLine("(kS came out negative: use 0)");
            telemetry.addLine("");
            telemetry.addLine("power  ->  rpm   (volts)");
            for (int i = 0; i < m; i++) {
                telemetry.addLine(String.format("%.2f  ->  %5.0f   (%.2f V)", powers[i], rpms[i], volts[i]));
            }
            telemetry.update();
            sleep(100);
        }
    }
}
