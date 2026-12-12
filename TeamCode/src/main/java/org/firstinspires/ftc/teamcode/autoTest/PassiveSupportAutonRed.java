package org.firstinspires.ftc.teamcode.autoTest;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Passive Support Auton Red Paths", group = "Test")
public class PassiveSupportAutonRed extends PassiveSupportAutonBlue {
    @Override
    protected boolean rotateBlueRoute() {
        return true;
    }
}
