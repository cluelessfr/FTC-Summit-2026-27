package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Passive Support Auto Blue", group = "Autonomous")
public class PassiveSupportAutoBlue extends OpMode {

    public Follower follower;
    private autonpaths paths;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        paths = new autonpaths();
        follower.setPose(paths.bluePassiveSupportStart);
    }

    @Override
    public void start() {
        if (follower != null) {
            follower.holdEnd.set(true);
            follower.follow(paths.bluePassiveSupportPath1());
        }
    }

    @Override
    public void loop() {
        if (follower != null) {
            follower.update();
        }

        telemetry.addData("Status", "Following Passive Support Path");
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
