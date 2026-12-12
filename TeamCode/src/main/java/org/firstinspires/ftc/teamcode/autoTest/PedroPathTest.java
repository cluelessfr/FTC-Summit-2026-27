package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.LatestPose;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;

abstract class PedroPathTest extends OpMode {
    private final ElapsedTime pause = new ElapsedTime();
    private Follower follower;
    private Leg[] route;
    private int legIndex;
    private boolean waiting;
    private PollenTurret turret;

    protected abstract Pose startPose();
    protected abstract Leg[] buildRoute(Pose start);
    protected boolean rotateBlueRoute() { return false; }
    protected PollenTurret.Alliance trackingAlliance() { return null; }
    protected void initMechanisms() { }
    protected void updateInitMechanisms() { }
    protected void startMechanisms() { }
    protected void updateMechanisms(Follower follower, PollenTurret turret, int legIndex,
                                    boolean waiting, double waitMillis) { }
    protected void stopMechanisms() { }

    @Override
    public final void init() {
        Pose start = startPose();
        route = buildRoute(start);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        new IntakeServos(hardwareMap);
        if (trackingAlliance() != null) {
            turret = new PollenTurret(hardwareMap, follower, trackingAlliance());
        }
        initMechanisms();
        telemetry.addData("Start pose (in, deg)", "%.2f, %.2f, %.0f",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Path segments", route.length);
        telemetry.update();
    }

    @Override
    public final void init_loop() {
        if (turret != null) {
            updateTracking(false);
            turret.addTelemetry(telemetry);
        }
        updateInitMechanisms();
    }

    @Override
    public final void start() {
        legIndex = 0;
        waiting = false;
        if (turret != null) turret.start();
        updateTracking(true);
        startMechanisms();
        // Hold each endpoint through its exported pause, and hold the final parking pose.
        follower.holdEnd.set(true);
        follower.follow(route[0].path);
    }

    @Override
    public final void loop() {
        updateTracking(true);
        if (legIndex < route.length && !follower.following()) {
            if (!waiting) {
                pause.reset();
                waiting = true;
            }
            double waitMillis = pause.milliseconds();
            if (waitMillis >= route[legIndex].pauseAfterMs) {
                legIndex++;
                waiting = false;
                if (legIndex < route.length) {
                    follower.follow(route[legIndex].path);
                }
            }
        }
        updateMechanisms(follower, turret, legIndex, waiting, waiting ? pause.milliseconds() : 0);

        telemetry.addData("Route", legIndex == route.length ? "Complete"
                : (waiting ? "Waiting after " : "Following ") + (legIndex + 1) + "/" + route.length);
        Pose pose = follower.pose();
        telemetry.addData("Pose (in, deg)", "%.2f, %.2f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (turret != null) turret.addTelemetry(telemetry);
        telemetry.update();
    }

    private void updateTracking(boolean driveEnabled) {
        long sampleStarted = System.nanoTime();
        if (driveEnabled) {
            follower.update();
        } else {
            // Refresh the shared pose during INIT before the drivetrain is enabled.
            follower.localizer.update();
        }
        long sampleNanos = sampleStarted + (System.nanoTime() - sampleStarted) / 2;
        if (turret != null) turret.updateFromPedro(sampleNanos);
    }

    @Override
    public final void stop() {
        stopMechanisms();
        if (turret != null) turret.stop();
        if (follower != null) {
            follower.stop();
            Pose pose = follower.pose();
            LatestPose.setPose(pose.x(), pose.y(), pose.heading());
        }
    }

    protected static Pose pose(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    protected static Pose routePose(double x, double y, double headingDeg, boolean rotated) {
        double fieldWidth = 2 * InitializePinpoint.FIELD_CENTER_INCHES;
        return new Pose(rotated ? fieldWidth - x : x, rotated ? fieldWidth - y : y,
                routeHeading(headingDeg, rotated));
    }

    protected static double routeHeading(double headingDeg, boolean rotated) {
        return Math.toRadians(headingDeg + (rotated ? 180 : 0));
    }

    protected static final class Leg {
        private final Path path;
        private final long pauseAfterMs;

        Leg(Path path) {
            this(path, 0);
        }

        Leg(Path path, long pauseAfterMs) {
            this.path = path;
            this.pauseAfterMs = pauseAfterMs;
        }
    }
}
