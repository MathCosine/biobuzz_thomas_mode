package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "TeleOp BLUE", group = "Competition")
public class TeleOpBlue extends MainTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
