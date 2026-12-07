package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** The two intake motors. setPower(+1) pulls balls in, setPower(-1) spits them out. */
public class Intake {
    private final DcMotorEx r, g;
    private double lastPower = Double.NaN;

    public Intake(HardwareMap hw) {
        r = hw.get(DcMotorEx.class, RobotConfig.INTAKE_R);
        g = hw.get(DcMotorEx.class, RobotConfig.INTAKE_G);
        r.setDirection(RobotConfig.INTAKE_R_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        g.setDirection(RobotConfig.INTAKE_G_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{r, g}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        setPower(0);
    }

    public void setPower(double power) {
        if (power == lastPower) return;
        r.setPower(power);
        g.setPower(power);
        lastPower = power;
    }
}
