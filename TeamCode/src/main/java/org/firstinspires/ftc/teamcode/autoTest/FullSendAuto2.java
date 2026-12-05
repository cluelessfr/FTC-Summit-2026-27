package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;

import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "2 - OtherFullSendAuton (Side)", group = "Autonomous")
public class FullSendAuto2 extends OpMode {
    public Follower follower;
    private autonpaths paths;

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        paths = new autonpaths();
        follower.setPose(paths.otherStart);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        if (follower != null) follower.stop();
        Scheduler.reset();
    }

    private static Command follow(Follower follower, Path path) {
        return com.pedropathing.ivy.pedro.PedroCommands.follow(follower, path);
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, paths.otherPath1()),
                follow(follower, paths.otherPath2()),
                follow(follower, paths.otherPath3()),
                follow(follower, paths.otherPath4()),

                follow(follower, paths.otherPath5())
        );
    }
}