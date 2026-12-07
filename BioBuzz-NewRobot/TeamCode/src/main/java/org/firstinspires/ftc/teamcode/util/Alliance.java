package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** Which side we're on. Decides which goal AprilTag to aim at. */
public enum Alliance {
    BLUE, RED;

    public int goalTag() {
        return this == BLUE ? RobotConfig.BLUE_GOAL_TAG : RobotConfig.RED_GOAL_TAG;
    }
}
