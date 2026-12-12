package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.turret.HiveOpeningAim.Alliance;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;

@Autonomous(name = "Active Support Auto Red", group = "Autonomous")
public class ActiveSupportAutoRed extends OpMode {

    public enum State {
        INITIALIZING,
        FOLLOWING_PATH,
        SHOOTING_SPINUP,
        SHOOTING_FEED,
        COMPLETE
    }

    private static Servo getServoOrNull(HardwareMap hardwareMap, String name) {
        try {
            return hardwareMap.get(Servo.class, name);
        } catch (Exception e) {
            return null;
        }
    }

    public static class Stopper {
        private final Servo servo;

        public Stopper(HardwareMap hardwareMap) {
            this.servo = getServoOrNull(hardwareMap, "stopper");
        }

        public void close() {
            if (servo != null) servo.setPosition(0.0);
        }

        public void open() {
            if (servo != null) servo.setPosition(1.0);
        }

        public void addTelemetry(Telemetry telemetry) {
            if (servo != null) {
                telemetry.addData("Stopper pos", "%.2f", servo.getPosition());
            }
        }
    }

    private static final double SHOT_SPINUP_TIMEOUT_MS = 500.0;
    private static final double SHOT_DURATION_MS = 2500.0;

    public Follower follower;
    private Path[] paths;
    private int pathIndex = 0;

    private InitializePinpoint pinpoint;
    private PollenTurret turret;
    private FlywheelMotor flywheel;
    private Stopper stopper;

    private State state = State.INITIALIZING;
    private String status = "Initializing";

    private final ElapsedTime shootingTimer = new ElapsedTime();
    private final ElapsedTime spinupTimer = new ElapsedTime();

    @Override
    public void init() {
        autonpaths autonPaths = new autonpaths();
        paths = new Path[]{
                autonPaths.redActiveSupportPath1(),
                autonPaths.redActiveSupportPath2()
        };

        follower = Constants.create(hardwareMap);
        follower.setPose(autonPaths.redActiveSupportStart);

        try {
            pinpoint = new InitializePinpoint(hardwareMap);
        } catch (Exception e) {
            pinpoint = null;
        }

        try {
            turret = new PollenTurret(hardwareMap, pinpoint, Alliance.RED);
        } catch (Exception e) {
            turret = null;
        }

        try {
            flywheel = new FlywheelMotor(hardwareMap);
        } catch (Exception e) {
            flywheel = null;
        }

        stopper = new Stopper(hardwareMap);

        state = State.INITIALIZING;
        status = "Initialized";
    }

    @Override
    public void start() {
        if (turret != null) turret.start();
        pathIndex = -1;
        advancePath();
    }

    @Override
    public void loop() {
        if (follower != null) follower.update();
        if (pinpoint != null) pinpoint.update();
        if (turret != null) turret.update();

        switch (state) {
            case FOLLOWING_PATH:
                if (follower != null && !follower.isBusy()) {
                    if (pathIndex == 0) {
                        beginShooting();
                    } else if (pathIndex == 1) {
                        advancePath();
                    }
                }
                break;

            case SHOOTING_SPINUP:
                if ((flywheel != null && flywheel.isReadyToFeed())
                        || spinupTimer.milliseconds() >= SHOT_SPINUP_TIMEOUT_MS) {
                    state = State.SHOOTING_FEED;
                    status = "Feeding shot (2500 ms total)";
                    if (stopper != null) stopper.open();
                }
                break;

            case SHOOTING_FEED:
                if (shootingTimer.milliseconds() >= SHOT_DURATION_MS) {
                    if (stopper != null) stopper.close();
                    if (flywheel != null) flywheel.stop();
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

    private void beginShooting() {
        shootingTimer.reset();
        spinupTimer.reset();
        if (flywheel != null) flywheel.spinUp1Ball();
        state = State.SHOOTING_SPINUP;
        status = "Shooting (2500 ms)";
    }

    private void advancePath() {
        pathIndex++;
        if (paths == null || pathIndex >= paths.length) {
            completeAuto();
            return;
        }

        state = State.FOLLOWING_PATH;
        status = "Following path " + (pathIndex + 1);
        if (follower != null) follower.follow(paths[pathIndex]);
    }

    private void closeAndStopAll() {
        if (stopper != null) stopper.close();
        if (flywheel != null) flywheel.stop();
    }

    private void completeAuto() {
        closeAndStopAll();
        if (follower != null) follower.stop();
        if (turret != null) turret.stop();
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

        if (state == State.SHOOTING_SPINUP) {
            telemetry.addData("Spin-up timeout remaining ms",
                    Math.max(0, SHOT_SPINUP_TIMEOUT_MS - spinupTimer.milliseconds()));
            if (flywheel != null) telemetry.addData("Flywheel ready", flywheel.isReadyToFeed());
        } else if (state == State.SHOOTING_FEED) {
            telemetry.addData("Shot feed remaining ms",
                    Math.max(0, SHOT_DURATION_MS - shootingTimer.milliseconds()));
        }

        if (pinpoint != null) pinpoint.addTelemetry(telemetry);
        if (turret != null) turret.addTelemetry(telemetry);
        if (flywheel != null) flywheel.addTelemetry(telemetry);
        if (stopper != null) stopper.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        closeAndStopAll();
        if (follower != null) follower.stop();
        if (turret != null) turret.stop();
        state = State.COMPLETE;
        status = "Stopped";
    }
}
