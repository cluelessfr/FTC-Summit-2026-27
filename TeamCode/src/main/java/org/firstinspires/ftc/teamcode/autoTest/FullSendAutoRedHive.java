package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.turret.HiveOpeningAim.Alliance;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;

@Autonomous(name = "Full Send Auto Red Hive", group = "Autonomous")
public class FullSendAutoRedHive extends OpMode {

    public enum State {
        INITIALIZING,
        FOLLOWING_PATH,
        SHOOTING_SPINUP,
        SHOOTING_FEED,
        GARDEN_INTAKE,
        FLOWER_INTAKE,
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

    public static class FlowerMech {
        private final Servo servo;

        public FlowerMech(HardwareMap hardwareMap) {
            this.servo = getServoOrNull(hardwareMap, "flower");
        }

        public void out() {
            if (servo != null) servo.setPosition(1.0);
        }

        public void stop() {
            if (servo != null) servo.setPosition(0.0);
        }

        public void addTelemetry(Telemetry telemetry) {
            if (servo != null) {
                telemetry.addData("Flower pos", "%.2f", servo.getPosition());
            }
        }
    }

    private static final double SHOT_SPINUP_TIMEOUT_MS = 500.0;
    private static final double SHOT_DURATION_MS = 2500.0;
    private static final double GARDEN_INTAKE_MS = 4000.0;
    private static final double FLOWER_RUN_MS = 5000.0;

    public Follower follower;
    private Path[] paths;
    private int pathIndex = 0;

    private InitializePinpoint pinpoint;
    private PollenTurret turret;
    private IntakeMotor intakeMotor;
    private IntakeServos intakeServos;
    private FlywheelMotor flywheel;
    private Stopper stopper;
    private FlowerMech flowerMech;
    private DcMotorEx transferMotor;

    private State state = State.INITIALIZING;
    private String status = "Initializing";

    private final ElapsedTime actionTimer = new ElapsedTime();
    private final ElapsedTime shootingTimer = new ElapsedTime();
    private final ElapsedTime spinupTimer = new ElapsedTime();

    @Override
    public void init() {
        autonpaths autonPaths = new autonpaths();
        paths = new Path[]{
                autonPaths.redHivePath1(),
                autonPaths.redHivePath2(),
                autonPaths.redHivePath3(),
                autonPaths.redHivePath4(),
                autonPaths.redHivePath5()
        };

        follower = Constants.create(hardwareMap);
        follower.setPose(autonPaths.redHiveStart);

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
            intakeMotor = new IntakeMotor(hardwareMap);
        } catch (Exception e) {
            intakeMotor = null;
        }

        try {
            intakeServos = new IntakeServos(hardwareMap);
        } catch (Exception e) {
            intakeServos = null;
        }

        try {
            flywheel = new FlywheelMotor(hardwareMap);
        } catch (Exception e) {
            flywheel = null;
        }

        try {
            transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        } catch (Exception e) {
            transferMotor = null;
        }

        stopper = new Stopper(hardwareMap);
        flowerMech = new FlowerMech(hardwareMap);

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
                        beginGardenIntake();
                    } else if (pathIndex == 2) {
                        beginShooting();
                    } else if (pathIndex == 3) {
                        beginFlowerIntake();
                    } else if (pathIndex == 4) {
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

            case GARDEN_INTAKE:
                if (actionTimer.milliseconds() >= GARDEN_INTAKE_MS) {
                    stopIntakeMotors();
                    if (intakeServos != null) intakeServos.retract();
                    advancePath();
                }
                break;

            case FLOWER_INTAKE:
                if (actionTimer.milliseconds() >= FLOWER_RUN_MS) {
                    stopIntakeMotors();
                    if (flowerMech != null) flowerMech.stop();
                    if (intakeServos != null) intakeServos.retract();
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

    private void stopIntakeMotors() {
        if (intakeMotor != null) intakeMotor.stop();
        if (transferMotor != null) transferMotor.setPower(0);
    }

    private void beginGardenIntake() {
        if (intakeServos != null) intakeServos.extendPollen();
        if (intakeMotor != null) intakeMotor.start();
        if (transferMotor != null) transferMotor.setPower(1.0);
        actionTimer.reset();
        state = State.GARDEN_INTAKE;
        status = "Garden intake running (4000 ms)";
    }

    private void beginFlowerIntake() {
        if (flowerMech != null) flowerMech.out();
        if (intakeServos != null) intakeServos.extendPollen();
        if (intakeMotor != null) intakeMotor.start();
        if (transferMotor != null) transferMotor.setPower(1.0);
        actionTimer.reset();
        state = State.FLOWER_INTAKE;
        status = "Flower mechanism running (5000 ms)";
    }

    private void beginShooting() {
        shootingTimer.reset();
        spinupTimer.reset();
        if (flywheel != null) flywheel.spinUp4Ball();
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
        stopIntakeMotors();
        if (intakeServos != null) intakeServos.retract();
        if (flowerMech != null) flowerMech.stop();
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
        telemetry.addData("Transfer motor configured", transferMotor != null);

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
        } else if (state == State.GARDEN_INTAKE) {
            telemetry.addData("Garden intake remaining ms",
                    Math.max(0, GARDEN_INTAKE_MS - actionTimer.milliseconds()));
        } else if (state == State.FLOWER_INTAKE) {
            telemetry.addData("Flower run remaining ms",
                    Math.max(0, FLOWER_RUN_MS - actionTimer.milliseconds()));
        }

        if (pinpoint != null) pinpoint.addTelemetry(telemetry);
        if (turret != null) turret.addTelemetry(telemetry);
        if (flywheel != null) flywheel.addTelemetry(telemetry);
        if (stopper != null) stopper.addTelemetry(telemetry);
        if (intakeServos != null) intakeServos.addTelemetry(telemetry);
        if (flowerMech != null) flowerMech.addTelemetry(telemetry);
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
