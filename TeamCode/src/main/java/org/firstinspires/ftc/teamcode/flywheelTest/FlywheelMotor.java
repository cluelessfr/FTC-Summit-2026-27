package org.firstinspires.ftc.teamcode.flywheelTest;

import com.qualcomm.hardware.lynx.commands.core.LynxSetMotorTargetVelocityCommand;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class FlywheelMotor {
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final int POWER_STEP_PERCENT = 5;
    private static final double STANDBY_RPM_OFFSET = 150;
    private static final double OPEN_STOPPER_BOOST_RPM = 25;
    public static final int MAX_SHOT_RPM = 3000;
    private static final double FEED_RPM_TOLERANCE = 75;
    private static final double FEED_RPM_RELEASE_TOLERANCE = 125;
    private static final long FEED_SETTLE_NANOS = 100_000_000;
    // Linear fit to the median distance and RPM of 5-inch bins in the blue far-CELL table.
    private static final double MIN_PLANNER_DISTANCE_INCHES = 17.48;
    private static final double MAX_PLANNER_DISTANCE_INCHES = 89.84;
    private static final double RPM_INTERCEPT = 1928;
    private static final double RPM_PER_INCH = 10.74;
    private static final String YELLOW_JACKET_PROFILE_TAG = "goBILDA5202SeriesMotor";
    private static final double YELLOW_JACKET_TICKS_PER_REV = 28;
    private static final double YELLOW_JACKET_MAX_RPM = 6000;
    // The external 2:1 reduction gives one flywheel turn per two motor output shaft turns.
    private static final double FLYWHEEL_REVOLUTIONS_PER_MOTOR_REVOLUTION = 0.5;
    private final DcMotorEx flywheelMotor;
    private final boolean adjustablePower;
    private final boolean velocityControl;
    private final double ticksPerFlywheelRevolution;
    private final boolean motorSpecified;
    private final String motorProfileName;
    private boolean flywheelRunning = false;
    private boolean lastPress = false;
    private int powerPercent = 100;
    private double targetRpm = Double.NaN;
    private boolean fullShotSpeed;
    private int commandedTicksPerSecond;
    private boolean velocityLimited;
    private long withinShotSpeedSince = -1;
    private boolean readyToFeed;

    public FlywheelMotor(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    public FlywheelMotor(HardwareMap hardwareMap, boolean adjustablePower) {
        this(hardwareMap, adjustablePower, false);
    }

    public static FlywheelMotor forDistanceBasedRpm(HardwareMap hardwareMap) {
        return forEncoderRpm(hardwareMap);
    }

    public static FlywheelMotor forEncoderRpm(HardwareMap hardwareMap) {
        return new FlywheelMotor(hardwareMap, false, true);
    }

    private FlywheelMotor(HardwareMap hardwareMap, boolean adjustablePower, boolean velocityControl) {
        this.adjustablePower = adjustablePower;
        this.velocityControl = velocityControl;
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "pollenFlywheel");
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        MotorConfigurationType motorType = flywheelMotor.getMotorType();
        if (velocityControl && YELLOW_JACKET_PROFILE_TAG.equals(motorType.getXmlTag())) {
            // The SDK family profile describes the 99.5:1 version. This flywheel uses the 1:1 motor.
            motorType = motorType.clone();
            motorType.setTicksPerRev(YELLOW_JACKET_TICKS_PER_REV);
            motorType.setGearing(1.0);
            motorType.setMaxRPM(YELLOW_JACKET_MAX_RPM);
            flywheelMotor.setMotorType(motorType);
        }
        motorProfileName = motorType.getName();
        ticksPerFlywheelRevolution = motorType.getTicksPerRev() / FLYWHEEL_REVOLUTIONS_PER_MOTOR_REVOLUTION;
        // The SDK's generic profile uses legacy Tetrix numbers. Require the actual motor profile.
        motorSpecified = !motorType.getXmlTag().equals(
                MotorConfigurationType.getUnspecifiedMotorType().getXmlTag());
        flywheelMotor.setMode(velocityControl ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        applyOutput();
    }

    private void updateTrigger(Gamepad gamepad) {
        boolean togglePressed = gamepad.left_trigger >= TRIGGER_THRESHOLD;
        if (togglePressed && !lastPress) {
            flywheelRunning = !flywheelRunning;
        }
        lastPress = togglePressed;
    }

    public void update(Gamepad gamepad) {
        updateTrigger(gamepad);
        if (adjustablePower) updateSelectedPower(gamepad);
        applyOutput();
    }

    public void updateForDistance(Gamepad gamepad, double distanceInches, boolean stopperOpen) {
        updateForRpm(gamepad, rpmForDistance(distanceInches), stopperOpen);
    }

    public void updateForRpm(Gamepad gamepad, double rpm, boolean stopperOpen) {
        updateTrigger(gamepad);
        fullShotSpeed = gamepad.circle;
        targetRpm = fullShotSpeed && stopperOpen && rpm > 0
                ? Math.min(MAX_SHOT_RPM, rpm + OPEN_STOPPER_BOOST_RPM) : rpm;
        applyOutput();
        boolean canFeed = fullShotSpeed && flywheelRunning && hasValidMotorProfile() && !velocityLimited
                && targetRpm > FEED_RPM_RELEASE_TOLERANCE;
        double tolerance = readyToFeed ? FEED_RPM_RELEASE_TOLERANCE : FEED_RPM_TOLERANCE;
        if (!canFeed || !(Math.abs(toFlywheelRpm(flywheelMotor.getVelocity()) - targetRpm) <= tolerance)) {
            withinShotSpeedSince = -1;
            readyToFeed = false;
        } else if (!readyToFeed) {
            long now = System.nanoTime();
            if (withinShotSpeedSince == -1) withinShotSpeedSince = now;
            readyToFeed = now - withinShotSpeedSince >= FEED_SETTLE_NANOS;
        }
    }

    public boolean isReadyToFeed() {
        return flywheelRunning && readyToFeed;
    }

    public static boolean isBeyondCalibratedRange(double distanceInches) {
        return distanceInches > MAX_PLANNER_DISTANCE_INCHES;
    }

    static double rpmForDistance(double distanceInches) {
        if (!Double.isFinite(distanceInches) || distanceInches < 0) return Double.NaN;
        double boundedDistance = Math.max(MIN_PLANNER_DISTANCE_INCHES,
                Math.min(MAX_PLANNER_DISTANCE_INCHES, distanceInches));
        return RPM_INTERCEPT + RPM_PER_INCH * boundedDistance;
    }

    private void updateSelectedPower(Gamepad gamepad) {
        boolean decrease = gamepad.dpadLeftWasPressed();
        boolean increase = gamepad.dpadRightWasPressed();
        if (decrease != increase) {
            powerPercent += increase ? POWER_STEP_PERCENT : -POWER_STEP_PERCENT;
            powerPercent = Math.max(0, Math.min(100, powerPercent));
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("Flywheel: left trigger toggles on/off.");
        if (velocityControl) {
            double measuredTicksPerSecond = flywheelMotor.getVelocity();
            telemetry.addData("Flywheel requested", hasRpmTarget()
                    ? String.format("%.0f RPM", targetRpm) : "Waiting for Pinpoint");
            if (hasValidMotorProfile()) {
                telemetry.addData("Flywheel RPM cmd / measured", "%.1f / %.1f",
                        toFlywheelRpm(commandedTicksPerSecond), toFlywheelRpm(measuredTicksPerSecond));
            }
            telemetry.addData("Flywheel ticks/s cmd / measured", "%d / %.0f",
                    commandedTicksPerSecond, measuredTicksPerSecond);
            telemetry.addData("Flywheel status", velocityStatus());
            return;
        }
        if (adjustablePower) telemetry.addData("Flywheel selected power", "%d%%", powerPercent);
        telemetry.addData("Flywheel status", flywheelRunning ? "RUNNING" : "STOPPED");
        telemetry.addData("Flywheel commanded power", "%.0f%%", flywheelMotor.getPower() * 100.0);
        telemetry.addData("Flywheel current draw", "%.2f A", flywheelMotor.getCurrent(CurrentUnit.AMPS));
    }

    public void addInitializationTelemetry(Telemetry telemetry) {
        if (velocityControl) {
            telemetry.addData("Flywheel motor profile", motorProfileName);
            if (hasValidMotorProfile()) {
                telemetry.addData("Flywheel encoder", "%.2f ticks/wheel rev", ticksPerFlywheelRevolution);
            } else {
                telemetry.addLine("Flywheel RPM requires the actual motor type in Robot Configuration.");
            }
        }
    }

    public void start() {
        flywheelRunning = true;
        applyOutput();
    }

    public void stop() {
        flywheelRunning = false;
        readyToFeed = false;
        withinShotSpeedSince = -1;
        applyOutput();
    }

    private boolean hasRpmTarget() {
        return Double.isFinite(targetRpm) && targetRpm >= 0;
    }

    private boolean hasValidMotorProfile() {
        return motorSpecified
                && Double.isFinite(ticksPerFlywheelRevolution) && ticksPerFlywheelRevolution > 0;
    }

    private double toFlywheelRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / ticksPerFlywheelRevolution;
    }

    private String velocityStatus() {
        if (!hasValidMotorProfile()) return "CHECK MOTOR PROFILE";
        if (!flywheelRunning) return "STOPPED";
        if (!hasRpmTarget()) return "WAITING FOR PINPOINT";
        if (velocityLimited) return "AT HUB COMMAND LIMIT";
        return !fullShotSpeed ? "STANDBY RPM" : isReadyToFeed() ? "READY TO FEED" : "WAITING FOR SHOT RPM";
    }

    private void applyOutput() {
        if (velocityControl) {
            double selectedRpm = fullShotSpeed ? targetRpm : Math.max(0, targetRpm - STANDBY_RPM_OFFSET);
            long requestedTicksPerSecond = flywheelRunning && hasRpmTarget() && hasValidMotorProfile()
                    ? Math.round(selectedRpm * ticksPerFlywheelRevolution / 60.0) : 0;
            int hubLimit = LynxSetMotorTargetVelocityCommand.apiVelocityLast;
            velocityLimited = requestedTicksPerSecond > hubLimit;
            commandedTicksPerSecond = (int) Math.min(requestedTicksPerSecond, hubLimit);
            flywheelMotor.setVelocity(commandedTicksPerSecond);
            return;
        }
        flywheelMotor.setPower(flywheelRunning ? powerPercent / 100.0 : 0.0);
    }
}
