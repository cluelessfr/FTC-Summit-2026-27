
package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Five Path Auto")
public class FullSendAutoBlueHive extends OpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==========================================
    // UPDATED POSES
    // ==========================================

    private final Pose start =
            poseFactory.of(86.2222, 133.4047, 270);

    private final Pose path1End =
            poseFactory.of(86.1064, 133.4984, 270);

    private final Pose point2Start =
            poseFactory.of(86.1064, 133.4984, 270);

    private final Pose point2 =
            poseFactory.of(131.8522, 130.7585, 90);

    private final Pose point2Control1 =
            poseFactory.of(113.61, 88.45, 0);

    private final Pose point3Start =
            poseFactory.of(131.8522, 130.7585, 90);

    private final Pose point3 =
            poseFactory.of(110.4574, 9.5554, 180);

    private final Pose point3Control1 =
            poseFactory.of(104.8834, 29.7887, 0);

    private final Pose point4Start =
            poseFactory.of(110.4574, 9.5554, 180);

    private final Pose point4 =
            poseFactory.of(104.3328, 11.8195, 180);

    private final Pose point5 =
            poseFactory.of(131.3338, 28.281, -94.4796);

    private final Pose point5Control1 =
            poseFactory.of(129.6531, 6.8275, 0);

    // ==========================================
    // PATHS
    // ==========================================

    private Path path1;
    private Path path2;
    private Path path3;
    private Path path4;
    private Path path5;

    private Path[] paths;

    // ==========================================
    // STATE
    // ==========================================

    private int pathIndex = 0;
    private boolean finished = false;

    // ==========================================
    // INIT
    // ==========================================

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        follower.setPose(start);

        buildPaths();

        telemetry.addLine("Five Path Auto Initialized");
        telemetry.addData("Start X", start.x());
        telemetry.addData("Start Y", start.y());
        telemetry.update();
    }

    // ==========================================
    // BUILD PATHS
    // ==========================================

    private void buildPaths() {

        path1 = com.pedropathing.api.Paths
                .line(start, path1End)
                .linear(start, path1End);

        path2 = com.pedropathing.api.Paths
                .curve(point2Start, point2Control1, point2)
                .linear(point2Start, point2);

        path3 = com.pedropathing.api.Paths
                .curve(point3Start, point3Control1, point3)
                .linear(point3Start, point3);

        path4 = com.pedropathing.api.Paths
                .line(point4Start, point4)
                .linear(point4Start, point4);

        path5 = com.pedropathing.api.Paths
                .curve(point4, point5Control1, point5)
                .reverseTangent();

        paths = new Path[] {
                path1,
                path2,
                path3,
                path4,
                path5
        };
    }

    // ==========================================
    // START
    // ==========================================

    @Override
    public void start() {

        pathIndex = 0;
        finished = false;

        follower.follow(paths[pathIndex]);
    }

    // ==========================================
    // LOOP
    // ==========================================

    @Override
    public void loop() {

        follower.update();

        if (!finished && !follower.isBusy()) {

            pathIndex++;

            if (pathIndex < paths.length) {

                follower.follow(paths[pathIndex]);

            } else {

                finished = true;
                follower.stop();
            }
        }

        // ======================================
        // TELEMETRY
        // ======================================

        telemetry.addData(
                "Current Path",
                finished ? "COMPLETE" : pathIndex + 1
        );

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Follower Busy", follower.isBusy());
        telemetry.addData("Finished", finished);

        telemetry.update();
    }

    // ==========================================
    // STOP
    // ==========================================

    @Override
    public void stop() {

        if (follower != null) {
            follower.stop();
        }
    }
}
