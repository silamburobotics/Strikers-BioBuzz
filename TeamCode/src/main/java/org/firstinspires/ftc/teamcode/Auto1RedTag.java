package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "1RedTag", group = "Auto")
public class Auto1RedTag extends Auto1TagBase {
    @Override
    protected boolean isRedAlliance() {
        return true;
    }
}
