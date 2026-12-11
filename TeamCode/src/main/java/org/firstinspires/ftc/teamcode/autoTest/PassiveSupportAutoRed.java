package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Passive Support Auto Red", group = "Autonomous")
public class PassiveSupportAutoRed extends OpMode {

    public Follower follower;
    private autonpaths paths;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        paths = new autonpaths();
        follower.setPose(paths.redPassiveSupportStart);
    }

    @Override
    public void start() {
        follower.follow(paths.redPassiveSupportPath1());
    }

    @Override
    public void loop() {
        if (follower != null) {
            follower.update();
        }

        telemetry.addData("Status", "Following Passive Support Path (Red)");
        if (follower != null) {
            telemetry.addData("Pedro X", "%.2f", follower.pose().x());
            telemetry.addData("Pedro Y", "%.2f", follower.pose().y());
            telemetry.addData("Pedro Heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower Busy", follower.isBusy());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
    }
}
