package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * TUNE: SERVO POSITIONS. Find the right numbers for the kicker, gate and lastPollen servos.
 *
 * D-pad left/right: pick a servo     D-pad up/down: move it 0.01     Bumpers: move it 0.05
 * A: jump to its REST/OPEN value from RobotConfig     B: jump to its FIRE/CLOSED value
 * Copy the numbers you like into RobotConfig.java.
 */
@TeleOp(name = "Tune: Servo Positions", group = "Tuning")
public class ServoTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        String[] names = {"kicker", "pollenGate", "lastPollen"};
        String[] restName = {"KICKER_REST", "GATE_OPEN", "LAST_REST"};
        String[] fireName = {"KICKER_FIRE", "GATE_CLOSED", "LAST_FIRE"};
        Servo[] servos = {
                hardwareMap.get(Servo.class, RobotConfig.KICKER),
                hardwareMap.get(Servo.class, RobotConfig.GATE),
                hardwareMap.get(Servo.class, RobotConfig.LAST_POLLEN),
        };
        for (Servo s : servos) s.setDirection(Servo.Direction.REVERSE); // same as Feeder
        double[] pos = {RobotConfig.KICKER_REST, RobotConfig.GATE_OPEN, RobotConfig.LAST_REST};
        int sel = 0;

        telemetry.addLine("TUNE: SERVO POSITIONS. Servos move after START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpadRightWasPressed()) sel = (sel + 1) % 3;
            if (gamepad1.dpadLeftWasPressed()) sel = (sel + 2) % 3;
            if (gamepad1.dpadUpWasPressed()) pos[sel] += 0.01;
            if (gamepad1.dpadDownWasPressed()) pos[sel] -= 0.01;
            if (gamepad1.rightBumperWasPressed()) pos[sel] += 0.05;
            if (gamepad1.leftBumperWasPressed()) pos[sel] -= 0.05;
            if (gamepad1.aWasPressed()) pos[sel] = restValue(sel);
            if (gamepad1.bWasPressed()) pos[sel] = fireValue(sel);
            pos[sel] = Math.max(0, Math.min(1, pos[sel]));

            for (int i = 0; i < 3; i++) servos[i].setPosition(pos[i]);

            for (int i = 0; i < 3; i++) {
                telemetry.addLine(String.format("%s %-11s %.3f", i == sel ? ">>" : "  ", names[i], pos[i]));
            }
            telemetry.addLine("");
            telemetry.addLine("Selected: " + names[sel]);
            telemetry.addLine("  put the resting number in " + restName[sel]);
            telemetry.addLine("  put the pushed/closed number in " + fireName[sel]);
            telemetry.update();
        }
    }

    private static double restValue(int i) {
        return i == 0 ? RobotConfig.KICKER_REST : i == 1 ? RobotConfig.GATE_OPEN : RobotConfig.LAST_REST;
    }

    private static double fireValue(int i) {
        return i == 0 ? RobotConfig.KICKER_FIRE : i == 1 ? RobotConfig.GATE_CLOSED : RobotConfig.LAST_FIRE;
    }
}
