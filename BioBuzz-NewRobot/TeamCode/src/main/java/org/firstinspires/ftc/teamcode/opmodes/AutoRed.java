package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Auto RED (shoot + park)", group = "Competition", preselectTeleOp = "TeleOp RED")
public class AutoRed extends AutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
