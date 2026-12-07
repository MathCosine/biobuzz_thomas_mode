package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Auto BLUE (shoot + park)", group = "Competition", preselectTeleOp = "TeleOp BLUE")
public class AutoBlue extends AutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
