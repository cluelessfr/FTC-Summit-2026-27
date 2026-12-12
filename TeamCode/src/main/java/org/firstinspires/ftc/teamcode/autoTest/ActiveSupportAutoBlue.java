package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Active Support Auto Blue", group = "Autonomous")
public class ActiveSupportAutoBlue extends OpMode {

    public enum State {
        INITIALIZING,
        FOLLOWING_PATH,
        WAITING_AT_SPOT,
        COMPLETE
    }

    private static final double WAIT_DURATION_MS = 2500.0;

    public Follower follower;
    private Path[] paths;
    private int pathIndex = 0;

    private State state = State.INITIALIZING;
    private String status = "Initializing";

    private final ElapsedTime waitTimer = new ElapsedTime();

    @Override
    public void init() {
        autonpaths autonPaths = new autonpaths();
        paths = new Path[]{
                autonPaths.blueActiveSupportPath1(),
                autonPaths.blueActiveSupportPath2()
        };

        follower = Constants.create(hardwareMap);
        follower.setPose(autonPaths.blueActiveSupportStart);

        state = State.INITIALIZING;
        status = "Initialized";
    }

    @Override
    public void start() {
        pathIndex = -1;
        advancePath();
    }

    @Override
    public void loop() {
        if (follower != null) {
            follower.update();
        }

        switch (state) {
            case FOLLOWING_PATH:
                if (follower != null && !follower.isBusy()) {
                    if (pathIndex == 0) {
                        waitTimer.reset();
                        state = State.WAITING_AT_SPOT;
                        status = "Waiting at spot (2500 ms)";
                    } else if (pathIndex == 1) {
                        advancePath();
                    }
                }
                break;

            case WAITING_AT_SPOT:
                if (waitTimer.milliseconds() >= WAIT_DURATION_MS) {
                    advancePath();
                }
                break;

            case INITIALIZING:
            case COMPLETE:
            default:
                break;
        }

        addTelemetry();
    }

    private void advancePath() {
        pathIndex++;
        if (paths == null || pathIndex >= paths.length) {
            completeAuto();
            return;
        }

        state = State.FOLLOWING_PATH;
        status = "Following path " + (pathIndex + 1);
        if (follower != null) {
            follower.holdEnd.set(true);
            follower.follow(paths[pathIndex]);
        }
    }

    private void completeAuto() {
        if (follower != null) follower.stop();
        state = State.COMPLETE;
        status = "Autonomous complete (Parked)";
    }

    private void addTelemetry() {
        telemetry.addData("Status", status);
        telemetry.addData("Auto state", state);
        telemetry.addData("Path", paths == null ? "0"
                : Math.min(pathIndex + 1, paths.length) + " / " + paths.length);

        if (follower != null) {
            telemetry.addData("Pedro X", "%.2f", follower.pose().x());
            telemetry.addData("Pedro Y", "%.2f", follower.pose().y());
            telemetry.addData("Pedro heading deg", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower busy", follower.isBusy());
        }

        if (state == State.WAITING_AT_SPOT) {
            telemetry.addData("Wait remaining ms",
                    Math.max(0, WAIT_DURATION_MS - waitTimer.milliseconds()));
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.stop();
        state = State.COMPLETE;
        status = "Stopped";
    }
}
