package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * The three servos that push balls into the flywheel: kicker, pollenGate, lastPollen.
 *
 * fireNext() starts ONE shot. It runs by itself over the next few loops (it never stops the
 * loop to wait), so the robot keeps driving and the flywheel keeps being controlled.
 *
 * THE RECIPE (change the timings/positions in RobotConfig, or the steps below if your robot works differently):
 *   Balls 1 to (BALLS_PER_LOAD - 1): kicker pushes -> kicker pulls back -> short wait
 *   Last ball: lastPollen pushes -> lastPollen pulls back -> (kicker push + pull back, if LAST_BALL_ALSO_USES_KICKER)
 */
public class Feeder {
    private enum Step { IDLE, KICK_PUSH, KICK_RETURN, LAST_PUSH, LAST_RETURN }

    private final Servo kicker, gate, last;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private Step step = Step.IDLE;
    private int ballsShot = 0;

    // Manual overrides from the operator controller (gamepad 2). Only used while no shot is running.
    public boolean manualKick = false;
    public boolean manualLast = false;
    public boolean manualGateClosed = false;

    private double lastKick = -1, lastGate = -1, lastLast = -1;

    public Feeder(HardwareMap hw) {
        kicker = hw.get(Servo.class, RobotConfig.KICKER);
        gate = hw.get(Servo.class, RobotConfig.GATE);
        last = hw.get(Servo.class, RobotConfig.LAST_POLLEN);
        // Same as your old ShooterTest.
        kicker.setDirection(Servo.Direction.REVERSE);
        gate.setDirection(Servo.Direction.REVERSE);
        last.setDirection(Servo.Direction.REVERSE);
    }

    /** Starts firing the next ball. Returns false (and does nothing) if a shot is already running. */
    public boolean fireNext() {
        if (isBusy()) return false;
        boolean isLastBall = ballsShot >= RobotConfig.BALLS_PER_LOAD - 1;
        ballsShot++;
        step = isLastBall ? Step.LAST_PUSH : Step.KICK_PUSH;
        stepTimer.reset();
        return true;
    }

    /**
     * Call once per loop.
     * @param shooting true while the driver is holding fire (keeps the gate open)
     */
    public void update(boolean shooting) {
        double t = stepTimer.seconds();
        switch (step) {
            case KICK_PUSH:
                if (t >= RobotConfig.KICK_PUSH_SEC) next(Step.KICK_RETURN);
                break;
            case KICK_RETURN:
                if (t >= RobotConfig.KICK_RETURN_SEC) next(Step.IDLE);
                break;
            case LAST_PUSH:
                if (t >= RobotConfig.LAST_PUSH_SEC) next(Step.LAST_RETURN);
                break;
            case LAST_RETURN:
                if (t >= RobotConfig.LAST_RETURN_SEC) {
                    next(RobotConfig.LAST_BALL_ALSO_USES_KICKER ? Step.KICK_PUSH : Step.IDLE);
                }
                break;
            default:
                break;
        }

        boolean idle = step == Step.IDLE;
        double kickPos = (step == Step.KICK_PUSH || (idle && manualKick)) ? RobotConfig.KICKER_FIRE : RobotConfig.KICKER_REST;
        double lastPos = (step == Step.LAST_PUSH || (idle && manualLast)) ? RobotConfig.LAST_FIRE : RobotConfig.LAST_REST;
        boolean gateClosed;
        if (shooting || !idle) gateClosed = false;
        else gateClosed = manualGateClosed || RobotConfig.GATE_CLOSED_WHEN_NOT_SHOOTING;
        double gatePos = gateClosed ? RobotConfig.GATE_CLOSED : RobotConfig.GATE_OPEN;

        // Only send a servo command when the position changes.
        if (kickPos != lastKick) { kicker.setPosition(kickPos); lastKick = kickPos; }
        if (lastPos != lastLast) { last.setPosition(lastPos); lastLast = lastPos; }
        if (gatePos != lastGate) { gate.setPosition(gatePos); lastGate = gatePos; }
    }

    private void next(Step s) {
        step = s;
        stepTimer.reset();
    }

    public boolean isBusy() { return step != Step.IDLE; }
    public boolean isEmpty() { return ballsShot >= RobotConfig.BALLS_PER_LOAD; }
    public int getBallsShot() { return ballsShot; }
    public void resetCount() { ballsShot = 0; }
}
