package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "1BlueTag", group = "Auto")
public class Auto1BlueTag extends Auto1TagBase {
    @Override
    protected boolean isRedAlliance() {
        return false;
    }
}
