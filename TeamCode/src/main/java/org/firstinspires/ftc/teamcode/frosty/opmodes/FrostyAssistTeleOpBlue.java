package org.firstinspires.ftc.teamcode.frosty.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Frosty Assist TeleOp BLUE", group = "Frosty")
public class FrostyAssistTeleOpBlue extends FrostyAssistTeleOp {
    @Override
    protected boolean isRed() { return false; }
}
