package org.firstinspires.ftc.teamcode.shooting;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Shows the shot status on the controller (PS4 / PS5 controllers have a light bar; Logitech ones don't).
 *   GREEN  = LOCKED: standing still in the sweet spot, all balls should go in
 *   YELLOW = READY: ok to shoot (maybe while moving)
 *   RED    = NOT READY
 *   PURPLE = NO GOAL: camera hasn't seen the goal recently
 * Also gives a short rumble the moment it becomes ready.
 */
public class DriverLights {
    private final Gamepad pad;
    private ShotSolver.Status shown = null;

    public DriverLights(Gamepad pad) {
        this.pad = pad;
    }

    public void show(ShotSolver.Status s) {
        if (s == shown) return; // only send a command when the color changes
        boolean wasReady = shown == ShotSolver.Status.READY || shown == ShotSolver.Status.LOCKED;
        switch (s) {
            case LOCKED:
                pad.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
                break;
            case READY:
                pad.setLedColor(1, 0.8, 0, Gamepad.LED_DURATION_CONTINUOUS);
                break;
            case NOT_READY:
                pad.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
                break;
            default:
                pad.setLedColor(0.6, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
                break;
        }
        boolean isReady = s == ShotSolver.Status.READY || s == ShotSolver.Status.LOCKED;
        // At most one rumble per second, so it doesn't buzz nonstop when it's right on the edge.
        if (RobotConfig.RUMBLE_WHEN_READY && isReady && !wasReady && sinceRumble.seconds() > 1.0) {
            pad.rumble(150);
            sinceRumble.reset();
        }
        shown = s;
    }

    private final ElapsedTime sinceRumble = new ElapsedTime();
}
