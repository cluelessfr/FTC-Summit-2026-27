package org.firstinspires.ftc.teamcode.autoTest;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.turret.PollenTurret;

@Autonomous(name = "Red Full Send Auton Red Paths", group = "Test")
public class FullSendAutonRed extends FullSendAutonBlue {
    @Override
    protected boolean rotateBlueRoute() {
        return true;
    }

    @Override
    protected PollenTurret.Alliance trackingAlliance() {
        return PollenTurret.Alliance.RED;
    }
}
