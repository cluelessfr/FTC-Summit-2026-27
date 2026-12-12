
package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Full Send Auto Blue Hive", group = "Autonomous")
public class FullSendAutoBlueHive extends OpMode {

    public enum State {
        INITIALIZING,
        FOLLOWING_PATH,
        SHOOTING_SHOT_1,
        GARDEN_INTAKE,
        SHOOTING_SHOT_2,
        FLOWER_INTAKE,
        COMPLETE
    }

    private static final double SHOT_1_DURATION_MS = 2500.0;
    private static final double GARDEN_INTAKE_MS = 4000.0;
    private static final double SHOT_2_DURATION_MS = 2500.0;
    private static final double FLOWER_RUN_MS = 5000.0;

    public Follower follower;

    private Path[] paths;
    private int pathIndex = 0;

    private State state = State.INITIALIZING;
    private String status = "Initializing";

    private final ElapsedTime actionTimer = new ElapsedTime();

    @Override
    public void init() {

        Paths autonPaths = new Paths();

        paths = new Path[]{
                autonPaths.path1(),
                autonPaths.path2(),
                autonPaths.path3(),
                autonPaths.path4(),
                autonPaths.path5()
        };

        follower = Constants.create(hardwareMap);
        follower.setPose(autonPaths.getStartPose());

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
                        actionTimer.reset();
                        state = State.SHOOTING_SHOT_1;
                        status = "Shooting Shot 1 (2500 ms)";

                    } else if (pathIndex == 1) {
                        actionTimer.reset();
                        state = State.GARDEN_INTAKE;
                        status = "Garden intake (4000 ms)";

                    } else if (pathIndex == 2) {
                        actionTimer.reset();
                        state = State.SHOOTING_SHOT_2;
                        status = "Shooting Shot 2 (2500 ms)";

                    } else if (pathIndex == 3) {
                        actionTimer.reset();
                        state = State.FLOWER_INTAKE;
                        status = "Flower intake (5000 ms)";

                    } else if (pathIndex == 4) {
                        advancePath();
                    }
                }
                break;

            case SHOOTING_SHOT_1:

                if (actionTimer.milliseconds() >= SHOT_1_DURATION_MS) {
                    advancePath();
                }
                break;

            case GARDEN_INTAKE:

                if (actionTimer.milliseconds() >= GARDEN_INTAKE_MS) {
                    advancePath();
                }
                break;

            case SHOOTING_SHOT_2:

                if (actionTimer.milliseconds() >= SHOT_2_DURATION_MS) {
                    advancePath();
                }
                break;

            case FLOWER_INTAKE:

                if (actionTimer.milliseconds() >= FLOWER_RUN_MS) {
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

        if (follower != null) {
            follower.stop();
        }

        state = State.COMPLETE;
        status = "Autonomous complete (Parked)";
    }

    private void addTelemetry() {

        telemetry.addData("Status", status);
        telemetry.addData("Auto state", state);

        telemetry.addData("Path", paths == null ? "0"
                : Math.min(pathIndex + 1, paths.length)
                  + " / " + paths.length);

        if (follower != null) {

            telemetry.addData("Pedro X", "%.2f", follower.pose().x());
            telemetry.addData("Pedro Y", "%.2f", follower.pose().y());

            telemetry.addData("Pedro heading deg", "%.1f",
                    Math.toDegrees(follower.pose().heading()));

            telemetry.addData("Follower busy", follower.isBusy());
        }

        if (state == State.SHOOTING_SHOT_1) {

            telemetry.addData("Shot 1 remaining ms",
                    Math.max(0, SHOT_1_DURATION_MS
                            - actionTimer.milliseconds()));

        } else if (state == State.GARDEN_INTAKE) {

            telemetry.addData("Garden intake remaining ms",
                    Math.max(0, GARDEN_INTAKE_MS
                            - actionTimer.milliseconds()));

        } else if (state == State.SHOOTING_SHOT_2) {

            telemetry.addData("Shot 2 remaining ms",
                    Math.max(0, SHOT_2_DURATION_MS
                            - actionTimer.milliseconds()));

        } else if (state == State.FLOWER_INTAKE) {

            telemetry.addData("Flower run remaining ms",
                    Math.max(0, FLOWER_RUN_MS
                            - actionTimer.milliseconds()));
        }

        telemetry.update();
    }

    @Override
    public void stop() {

        if (follower != null) {
            follower.stop();
        }

        state = State.COMPLETE;
        status = "Stopped";
    }
}
