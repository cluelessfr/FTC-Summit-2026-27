
package org.firstinspires.ftc.teamcode.flywheelTest;

import com.qualcomm.hardware.lynx.commands.core.LynxSetMotorTargetVelocityCommand;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class FlywheelMotor {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final int POWER_STEP_PERCENT = 5;

    private static final double STANDBY_RPM_OFFSET = 150;
    private static final double OPEN_STOPPER_BOOST_RPM = 25;
    public static final int MAX_SHOT_RPM = 3000;

    private static final double FEED_RPM_TOLERANCE = 75;
    private static final double FEED_RPM_RELEASE_TOLERANCE = 125;
    private static final long FEED_SETTLE_NANOS = 100_000_000L;

    // Original distance-based RPM curve, used as a fallback.
    private static final double MIN_PLANNER_DISTANCE_INCHES = 17.48;
    private static final double MAX_PLANNER_DISTANCE_INCHES = 89.84;
    private static final double RPM_INTERCEPT = 1928;
    private static final double RPM_PER_INCH = 10.74;

    public enum ShotZone {
        A1, A2, A3, A4, A5, A6,
        B1, B2, B3, B4, B5, B6
    }

    public enum Alliance {
        BLUE, RED
    }

    public enum HiveSide {
        BACK, AUDIENCE
    }

    // Field dimensions and coordinate conversion.
    private static final double TILE_INCHES = 24.0;
    private static final double FIELD_HALF_INCHES = 72.0;

    private static final boolean BLUE_AT_LOW_PINPOINT_X = true;
    private static final boolean AUDIENCE_AT_HIGH_PINPOINT_Y = true;

    private static final Alliance DEFAULT_DISTANCE_ALLIANCE =
            Alliance.BLUE;

    // Columns: 1 ball, 2 balls, 3 balls, 4 balls.
    // Calibration measured against the blue back hive.
    private static final double[][] ZONE_RPM = {
            {2300, 2550, 2650, 2600}, // A1
            {2250, 2350, 2450, 2500}, // A2
            {2200, 2350, 2400, 2450}, // A3
            {2250, 2350, 2450, 2500}, // A4
            {2300, 2550, 2650, 2600}, // A5
            {2500, 2750, 2700, 2800}, // A6

            {Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN}, // B1

            {2200, 2300, 2400, 2450}, // B2
            {2150, 2300, 2350, 2400}, // B3
            {2200, 2300, 2400, 2450}, // B4
            {2250, 2500, 2600, 2550}, // B5
            {2450, 2700, 2650, 2750}  // B6
    };

    // Current-based ball estimation.
    private static final double TWO_TO_THREE_AMPS = 4.25;
    private static final double CURRENT_FILTER_SECONDS = 0.12;
    private static final double ESTIMATOR_RPM_TOLERANCE = 100;

    private static final long CURRENT_SETTLE_NANOS =
            200_000_000L;

    private static final long POWER_MODE_SETTLE_NANOS =
            500_000_000L;

    private static final long BALL_CONFIRM_NANOS =
            150_000_000L;

    // Motor configuration.
    private static final String YELLOW_JACKET_PROFILE_TAG =
            "goBILDA5202SeriesMotor";

    private static final double YELLOW_JACKET_TICKS_PER_REV = 28;
    private static final double YELLOW_JACKET_MAX_RPM = 6000;

    // External 2:1 reduction.
    private static final double
            FLYWHEEL_REVOLUTIONS_PER_MOTOR_REVOLUTION = 0.5;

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
    private double baseShotRpm = Double.NaN;

    private boolean fullShotSpeed;
    private int commandedTicksPerSecond;
    private boolean velocityLimited;

    private long withinShotSpeedSince = -1;
    private boolean readyToFeed;

    // Coordinate calibration state.
    private ShotZone activeShotZone;
    private Alliance alliance;
    private HiveSide activeHiveSide;

    private GoBildaPinpointDriver sharedPinpoint;
    private boolean sharedPoseRequested;
    private boolean usingDistanceFallback;
    private boolean coordinateMode;

    private double fieldX = Double.NaN;
    private double fieldY = Double.NaN;

    // Ball estimation state.
    private int calibrationBallCount = 1;
    private int estimatedBallCount = -1;
    private int candidateBallCount = -1;

    private long candidateSince = -1;
    private long currentStableSince = -1;
    private long lastCurrentSample = -1;

    private double lastEstimatorCommand = Double.NaN;
    private double rawCurrentAmps = Double.NaN;
    private double filteredCurrentAmps = Double.NaN;

    private boolean ballEstimateFresh;

    public FlywheelMotor(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    public FlywheelMotor(
            HardwareMap hardwareMap,
            boolean adjustablePower
    ) {
        this(hardwareMap, adjustablePower, false);
    }

    public static FlywheelMotor forDistanceBasedRpm(
            HardwareMap hardwareMap
    ) {
        return forDistanceBasedRpm(
                hardwareMap,
                DEFAULT_DISTANCE_ALLIANCE
        );
    }

    // Accepts the existing TeleOp alliance enum.
    public static FlywheelMotor forDistanceBasedRpm(
            HardwareMap hardwareMap,
            Enum<?> selectedAlliance
    ) {
        if (selectedAlliance == null) {
            throw new IllegalArgumentException(
                    "Select an alliance."
            );
        }

        FlywheelMotor motor = forEncoderRpm(hardwareMap);

        motor.setAlliance(
                Alliance.valueOf(selectedAlliance.name())
        );

        motor.sharedPoseRequested = true;

        // Access the existing Pinpoint device.
        // Do not initialize, reset, or update it again.
        try {
            motor.sharedPinpoint = hardwareMap.get(
                    GoBildaPinpointDriver.class,
                    "pinpoint"
            );
        } catch (IllegalArgumentException missingPinpoint) {
            motor.sharedPinpoint = null;
        }

        return motor;
    }

    public static FlywheelMotor forEncoderRpm(
            HardwareMap hardwareMap
    ) {
        return new FlywheelMotor(
                hardwareMap,
                false,
                true
        );
    }

    private FlywheelMotor(
            HardwareMap hardwareMap,
            boolean adjustablePower,
            boolean velocityControl
    ) {
        this.adjustablePower = adjustablePower;
        this.velocityControl = velocityControl;

        flywheelMotor = hardwareMap.get(
                DcMotorEx.class,
                "pollenFlywheel"
        );

        flywheelMotor.setDirection(
                DcMotorSimple.Direction.FORWARD
        );

        MotorConfigurationType motorType =
                flywheelMotor.getMotorType();

        if (velocityControl
                && YELLOW_JACKET_PROFILE_TAG.equals(
                motorType.getXmlTag())) {

            motorType = motorType.clone();

            motorType.setTicksPerRev(
                    YELLOW_JACKET_TICKS_PER_REV
            );

            motorType.setGearing(1.0);

            motorType.setMaxRPM(
                    YELLOW_JACKET_MAX_RPM
            );

            flywheelMotor.setMotorType(motorType);
        }

        motorProfileName = motorType.getName();

        ticksPerFlywheelRevolution =
                motorType.getTicksPerRev()
                        / FLYWHEEL_REVOLUTIONS_PER_MOTOR_REVOLUTION;

        motorSpecified = !motorType.getXmlTag().equals(
                MotorConfigurationType
                        .getUnspecifiedMotorType()
                        .getXmlTag()
        );

        flywheelMotor.setMode(
                velocityControl
                        ? DcMotor.RunMode.RUN_USING_ENCODER
                        : DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        applyOutput();
    }

    private void updateTrigger(Gamepad gamepad) {
        boolean togglePressed =
                gamepad.left_trigger >= TRIGGER_THRESHOLD;

        if (togglePressed && !lastPress) {
            flywheelRunning = !flywheelRunning;
        }

        lastPress = togglePressed;
    }

    public void update(Gamepad gamepad) {
        updateTrigger(gamepad);

        if (adjustablePower) {
            updateSelectedPower(gamepad);
        }

        applyOutput();
        updateBallEstimate();
    }

    // Existing TeleOp method. Automatically uses Pinpoint
    // coordinates when available.
    public void updateForDistance(
            Gamepad gamepad,
            double distanceInches,
            boolean stopperOpen
    ) {
        if (sharedPinpoint == null
                || sharedPinpoint.getDeviceStatus()
                != GoBildaPinpointDriver.DeviceStatus.READY) {

            updateForRpm(
                    gamepad,
                    rpmForDistance(distanceInches),
                    stopperOpen
            );

            usingDistanceFallback = true;
            return;
        }

        coordinateMode = true;

        fieldX = officialXFromPinpoint(
                sharedPinpoint.getPosY(DistanceUnit.INCH)
        );

        fieldY = officialYFromPinpoint(
                sharedPinpoint.getPosX(DistanceUnit.INCH)
        );

        activeHiveSide = hiveSideForCoordinates(
                fieldX,
                fieldY
        );

        activeShotZone = zoneForCoordinates(
                fieldX,
                fieldY,
                alliance,
                activeHiveSide
        );

        updateTrigger(gamepad);

        calibrationBallCount =
                Math.max(1, estimatedBallCount);

        double rpm = rpmForZone(
                activeShotZone,
                calibrationBallCount
        );

        // Fall back to the original RPM curve outside
        // calibrated zones, including B1.
        usingDistanceFallback = !Double.isFinite(rpm);

        if (usingDistanceFallback) {
            rpm = rpmForDistance(distanceInches);
        }

        applyRpmRequest(gamepad, rpm, stopperOpen);
    }

    public static double officialXFromPinpoint(
            double pinpointY
    ) {
        return AUDIENCE_AT_HIGH_PINPOINT_Y
                ? pinpointY - FIELD_HALF_INCHES
                : FIELD_HALF_INCHES - pinpointY;
    }

    public static double officialYFromPinpoint(
            double pinpointX
    ) {
        return BLUE_AT_LOW_PINPOINT_X
                ? FIELD_HALF_INCHES - pinpointX
                : pinpointX - FIELD_HALF_INCHES;
    }

    public void updateForRpm(
            Gamepad gamepad,
            double rpm,
            boolean stopperOpen
    ) {
        usingDistanceFallback = false;
        activeShotZone = null;
        coordinateMode = false;
        activeHiveSide = null;

        updateTrigger(gamepad);
        applyRpmRequest(gamepad, rpm, stopperOpen);
    }

    public void updateForZone(
            Gamepad gamepad,
            ShotZone zone,
            boolean stopperOpen
    ) {
        if (!velocityControl) {
            throw new IllegalStateException(
                    "Zone control requires encoder RPM mode."
            );
        }

        coordinateMode = false;
        activeHiveSide = null;

        updateZoneRequest(gamepad, zone, stopperOpen);
    }

    private void updateZoneRequest(
            Gamepad gamepad,
            ShotZone zone,
            boolean stopperOpen
    ) {
        if (!velocityControl) {
            throw new IllegalStateException(
                    "Zone control requires encoder RPM mode."
            );
        }

        updateTrigger(gamepad);

        usingDistanceFallback = false;
        activeShotZone = zone;

        calibrationBallCount =
                Math.max(1, estimatedBallCount);

        applyRpmRequest(
                gamepad,
                rpmForZone(zone, calibrationBallCount),
                stopperOpen
        );
    }

    public static double rpmForZone(
            ShotZone zone,
            int ballCount
    ) {
        if (zone == null || ballCount < 0 || ballCount > 4) {
            return Double.NaN;
        }

        return ZONE_RPM[zone.ordinal()]
                [Math.max(1, ballCount) - 1];
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public ShotZone getActiveShotZone() {
        return activeShotZone;
    }

    private static boolean isOnField(double x, double y) {
        return Double.isFinite(x)
                && Double.isFinite(y)
                && Math.abs(x) <= FIELD_HALF_INCHES
                && Math.abs(y) <= FIELD_HALF_INCHES;
    }

    private static int officialColumn(double y) {
        return Math.min(
                5,
                (int) Math.floor(
                        (y + FIELD_HALF_INCHES) / TILE_INCHES
                )
        );
    }

    private static int officialRow(double x) {
        return Math.min(
                5,
                (int) Math.floor(
                        (FIELD_HALF_INCHES - x) / TILE_INCHES
                )
        );
    }

    public static String officialTileForCoordinates(
            double xInches,
            double yInches
    ) {
        if (!isOnField(xInches, yInches)) {
            return null;
        }

        return String.valueOf(
                (char) ('A' + officialColumn(yInches))
        ) + (officialRow(xInches) + 1);
    }

    public static ShotZone zoneForCoordinates(
            double xInches,
            double yInches,
            Alliance alliance,
            HiveSide side
    ) {
        if (alliance == null
                || side == null
                || !isOnField(xInches, yInches)) {

            return null;
        }

        // Reflect coordinates to the original
        // blue-back calibration frame.
        double blueBackX = side == HiveSide.AUDIENCE
                ? -xInches
                : xInches;

        double blueBackY = alliance == Alliance.RED
                ? -yInches
                : yInches;

        int row = officialRow(blueBackX);
        int column = officialColumn(blueBackY);

        if (row < 4) {
            return null;
        }

        int strip = 5 - row;
        int number = 5 - column;

        return ShotZone.values()[strip * 6 + number];
    }

    public static double rpmForCoordinates(
            double xInches,
            double yInches,
            Alliance alliance,
            HiveSide side,
            int balls
    ) {
        return rpmForZone(
                zoneForCoordinates(
                        xInches,
                        yInches,
                        alliance,
                        side
                ),
                balls
        );
    }

    public static HiveSide hiveSideForCoordinates(
            double xInches,
            double yInches
    ) {
        if (!isOnField(xInches, yInches)
                || xInches == 0.0) {
            return null;
        }

        return xInches < 0
                ? HiveSide.BACK
                : HiveSide.AUDIENCE;
    }

    public static ShotZone zoneForCoordinates(
            double xInches,
            double yInches,
            Alliance alliance
    ) {
        return zoneForCoordinates(
                xInches,
                yInches,
                alliance,
                hiveSideForCoordinates(xInches, yInches)
        );
    }

    public void updateForCoordinates(
            Gamepad gamepad,
            double xInches,
            double yInches,
            boolean stopperOpen
    ) {
        updateForCoordinates(
                gamepad,
                xInches,
                yInches,
                hiveSideForCoordinates(xInches, yInches),
                stopperOpen
        );
    }

    public void updateForCoordinates(
            Gamepad gamepad,
            Pose2D pose,
            boolean stopperOpen
    ) {
        updateForCoordinates(
                gamepad,
                pose == null
                        ? Double.NaN
                        : pose.getX(DistanceUnit.INCH),
                pose == null
                        ? Double.NaN
                        : pose.getY(DistanceUnit.INCH),
                stopperOpen
        );
    }

    public void updateForCoordinates(
            Gamepad gamepad,
            double xInches,
            double yInches,
            HiveSide side,
            boolean stopperOpen
    ) {
        coordinateMode = true;
        fieldX = xInches;
        fieldY = yInches;
        activeHiveSide = side;

        updateZoneRequest(
                gamepad,
                zoneForCoordinates(
                        xInches,
                        yInches,
                        alliance,
                        side
                ),
                stopperOpen
        );
    }

    public void updateForCoordinates(
            Gamepad gamepad,
            double xInches,
            double yInches,
            Alliance alliance,
            HiveSide side,
            boolean stopperOpen
    ) {
        setAlliance(alliance);

        updateForCoordinates(
                gamepad,
                xInches,
                yInches,
                side,
                stopperOpen
        );
    }

    public void updateForCoordinates(
            Gamepad gamepad,
            Pose2D pose,
            HiveSide side,
            boolean stopperOpen
    ) {
        updateForCoordinates(
                gamepad,
                pose == null
                        ? Double.NaN
                        : pose.getX(DistanceUnit.INCH),
                pose == null
                        ? Double.NaN
                        : pose.getY(DistanceUnit.INCH),
                side,
                stopperOpen
        );
    }

    public void updateForCoordinates(
            Gamepad gamepad,
            Pose2D pose,
            Alliance alliance,
            HiveSide side,
            boolean stopperOpen
    ) {
        setAlliance(alliance);

        updateForCoordinates(
                gamepad,
                pose,
                side,
                stopperOpen
        );
    }

    // RPM and stopper readiness control.
    private void applyRpmRequest(
            Gamepad gamepad,
            double rpm,
            boolean stopperOpen
    ) {
        fullShotSpeed = gamepad.circle;

        baseShotRpm = Double.isFinite(rpm) && rpm >= 0
                ? Math.min(MAX_SHOT_RPM, rpm)
                : Double.NaN;

        targetRpm = fullShotSpeed
                && stopperOpen
                && baseShotRpm > 0
                ? Math.min(
                MAX_SHOT_RPM,
                baseShotRpm + OPEN_STOPPER_BOOST_RPM
        )
                : baseShotRpm;

        applyOutput();
        updateBallEstimate();

        boolean canFeed =
                fullShotSpeed
                        && flywheelRunning
                        && hasValidMotorProfile()
                        && !velocityLimited
                        && targetRpm > FEED_RPM_RELEASE_TOLERANCE;

        // Once ready, use a larger release tolerance.
        // The 25 RPM stopper boost does not automatically
        // invalidate the ready-to-feed state.
        double tolerance = readyToFeed
                ? FEED_RPM_RELEASE_TOLERANCE
                : FEED_RPM_TOLERANCE;

        double measuredRpm = toFlywheelRpm(
                flywheelMotor.getVelocity()
        );

        if (!canFeed
                || !(Math.abs(measuredRpm - targetRpm)
                <= tolerance)) {

            withinShotSpeedSince = -1;
            readyToFeed = false;

        } else if (!readyToFeed) {

            long now = System.nanoTime();

            if (withinShotSpeedSince == -1) {
                withinShotSpeedSince = now;
            }

            readyToFeed =
                    now - withinShotSpeedSince
                            >= FEED_SETTLE_NANOS;
        }
    }

    // Convert measured motor current to an estimated
    // number of pollen balls.
    public static int estimateBallsFromCurrent(double amps) {
        if (!Double.isFinite(amps) || amps < 0) {
            return -1;
        }

        if (amps < 2.0) return 0;
        if (amps < 3.5) return 1;
        if (amps < TWO_TO_THREE_AMPS) return 2;
        if (amps < 5.0) return 3;

        return 4;
    }

    public int getEstimatedBallCount() {
        return estimatedBallCount;
    }

    public boolean isBallEstimateFresh() {
        return ballEstimateFresh;
    }

    public double getFilteredCurrentAmps() {
        return filteredCurrentAmps;
    }

    private void resetCurrentWindow() {
        currentStableSince = -1;
        lastCurrentSample = -1;

        filteredCurrentAmps = Double.NaN;

        candidateBallCount = -1;
        candidateSince = -1;
        ballEstimateFresh = false;
    }

    private void updateBallEstimate() {
        rawCurrentAmps = flywheelMotor.getCurrent(
                CurrentUnit.AMPS
        );

        double command = velocityControl
                ? commandedTicksPerSecond
                : flywheelMotor.getPower();

        if (!flywheelRunning || command <= 0) {
            resetCurrentWindow();

            estimatedBallCount = -1;
            lastEstimatorCommand = Double.NaN;

            return;
        }

        if (Double.compare(
                command,
                lastEstimatorCommand
        ) != 0) {

            resetCurrentWindow();
            lastEstimatorCommand = command;
        }

        // Do not count acceleration current as balls.
        boolean speedStable = !velocityControl
                || (hasValidMotorProfile()
                && !velocityLimited
                && Math.abs(
                toFlywheelRpm(flywheelMotor.getVelocity())
                        - toFlywheelRpm(commandedTicksPerSecond)
        ) <= ESTIMATOR_RPM_TOLERANCE);

        if (!speedStable
                || !Double.isFinite(rawCurrentAmps)
                || rawCurrentAmps < 0) {

            resetCurrentWindow();
            return;
        }

        long now = System.nanoTime();

        if (currentStableSince < 0) {
            currentStableSince = now;
        }

        long settleTime = velocityControl
                ? CURRENT_SETTLE_NANOS
                : POWER_MODE_SETTLE_NANOS;

        if (now - currentStableSince < settleTime) {
            return;
        }

        // Exponential moving average.
        if (lastCurrentSample < 0) {
            filteredCurrentAmps = rawCurrentAmps;

        } else {
            double dt = (now - lastCurrentSample) / 1e9;

            double alpha =
                    1.0 - Math.exp(-dt / CURRENT_FILTER_SECONDS);

            filteredCurrentAmps += alpha
                    * (rawCurrentAmps - filteredCurrentAmps);
        }

        lastCurrentSample = now;

        int candidate = estimateBallsFromCurrent(
                filteredCurrentAmps
        );

        if (candidate != candidateBallCount) {
            candidateBallCount = candidate;
            candidateSince = now;
        }

        if (now - candidateSince >= BALL_CONFIRM_NANOS) {
            estimatedBallCount = candidateBallCount;
            ballEstimateFresh = true;

        } else {
            ballEstimateFresh = false;
        }
    }

    public boolean isReadyToFeed() {
        return flywheelRunning && readyToFeed;
    }

    public static boolean isBeyondCalibratedRange(
            double distanceInches
    ) {
        return distanceInches > MAX_PLANNER_DISTANCE_INCHES;
    }

    static double rpmForDistance(double distanceInches) {
        if (!Double.isFinite(distanceInches)
                || distanceInches < 0) {

            return Double.NaN;
        }

        double boundedDistance = Math.max(
                MIN_PLANNER_DISTANCE_INCHES,
                Math.min(
                        MAX_PLANNER_DISTANCE_INCHES,
                        distanceInches
                )
        );

        return RPM_INTERCEPT
                + RPM_PER_INCH * boundedDistance;
    }

    private void updateSelectedPower(Gamepad gamepad) {
        boolean decrease = gamepad.dpadLeftWasPressed();
        boolean increase = gamepad.dpadRightWasPressed();

        if (decrease != increase) {
            powerPercent += increase
                    ? POWER_STEP_PERCENT
                    : -POWER_STEP_PERCENT;

            powerPercent = Math.max(
                    0,
                    Math.min(100, powerPercent)
            );
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine(
                "Flywheel: left trigger toggles on/off."
        );

        if (sharedPoseRequested) {
            telemetry.addData(
                    "Flywheel RPM source",
                    sharedPinpoint == null
                            ? "Legacy distance curve (no Pinpoint)"
                            : usingDistanceFallback
                            ? "Legacy distance curve (fallback)"
                            : "Shared Pinpoint / heat map"
            );

            telemetry.addData(
                    "Flywheel selected alliance",
                    alliance
            );
        }

        telemetry.addData(
                "Flywheel current draw",
                "%.2f A",
                rawCurrentAmps
        );

        telemetry.addData(
                "Flywheel filtered current",
                Double.isFinite(filteredCurrentAmps)
                        ? String.format(
                        "%.2f A",
                        filteredCurrentAmps
                )
                        : "Settling"
        );

        telemetry.addData(
                "Estimated balls",
                estimatedBallCount < 0
                        ? "Unknown"
                        : estimatedBallCount
                        + (ballEstimateFresh
                        ? ""
                        : " (last confirmed)")
        );

        if (coordinateMode) {
            telemetry.addData(
                    "Flywheel field position (in)",
                    "%.1f, %.1f",
                    fieldX,
                    fieldY
            );

            telemetry.addData(
                    "Official field tile",
                    officialTileForCoordinates(fieldX, fieldY)
            );

            telemetry.addData(
                    "Flywheel alliance",
                    alliance == null ? "NOT SET" : alliance
            );

            telemetry.addData(
                    "Target hive side",
                    activeHiveSide == null
                            ? "UNKNOWN"
                            : activeHiveSide
            );
        }

        if (coordinateMode || activeShotZone != null) {
            telemetry.addData(
                    "Blue-back calibration zone",
                    activeShotZone == null
                            ? "OUTSIDE MAP"
                            : activeShotZone
            );

            telemetry.addData(
                    "RPM table ball count",
                    calibrationBallCount
            );
        }

        if (velocityControl) {
            double measuredTicksPerSecond =
                    flywheelMotor.getVelocity();

            telemetry.addData(
                    "Flywheel requested",
                    hasRpmTarget()
                            ? String.format(
                            "%.0f RPM",
                            targetRpm
                    )
                            : (coordinateMode || activeShotZone != null)
                            ? "No zone calibration"
                            : "Waiting for Pinpoint"
            );

            if (hasValidMotorProfile()) {
                telemetry.addData(
                        "Flywheel RPM cmd / measured",
                        "%.1f / %.1f",
                        toFlywheelRpm(commandedTicksPerSecond),
                        toFlywheelRpm(measuredTicksPerSecond)
                );
            }

            telemetry.addData(
                    "Flywheel ticks/s cmd / measured",
                    "%d / %.0f",
                    commandedTicksPerSecond,
                    measuredTicksPerSecond
            );

            telemetry.addData(
                    "Flywheel status",
                    velocityStatus()
            );

            telemetry.addData(
                    "Flywheel ready to feed",
                    isReadyToFeed()
            );

            return;
        }

        if (adjustablePower) {
            telemetry.addData(
                    "Flywheel selected power",
                    "%d%%",
                    powerPercent
            );
        }

        telemetry.addData(
                "Flywheel status",
                flywheelRunning ? "RUNNING" : "STOPPED"
        );

        telemetry.addData(
                "Flywheel commanded power",
                "%.0f%%",
                flywheelMotor.getPower() * 100.0
        );
    }

    public void addInitializationTelemetry(
            Telemetry telemetry
    ) {
        if (sharedPoseRequested) {
            telemetry.addData(
                    "Flywheel selected alliance",
                    alliance
            );

            telemetry.addData(
                    "Flywheel RPM source",
                    sharedPinpoint == null
                            ? "Legacy distance curve (no Pinpoint)"
                            : usingDistanceFallback
                            ? "Legacy distance curve (fallback)"
                            : "Shared Pinpoint / heat map"
            );
        }

        if (velocityControl) {
            telemetry.addData(
                    "Flywheel motor profile",
                    motorProfileName
            );

            if (hasValidMotorProfile()) {
                telemetry.addData(
                        "Flywheel encoder",
                        "%.2f ticks/wheel rev",
                        ticksPerFlywheelRevolution
                );

            } else {
                telemetry.addLine(
                        "Flywheel RPM requires the actual motor "
                                + "type in Robot Configuration."
                );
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

        resetCurrentWindow();

        estimatedBallCount = -1;
        lastEstimatorCommand = Double.NaN;
        rawCurrentAmps = Double.NaN;

        applyOutput();
    }

    private boolean hasRpmTarget() {
        return Double.isFinite(targetRpm)
                && targetRpm >= 0;
    }

    private boolean hasValidMotorProfile() {
        return motorSpecified
                && Double.isFinite(ticksPerFlywheelRevolution)
                && ticksPerFlywheelRevolution > 0;
    }

    private double toFlywheelRpm(double ticksPerSecond) {
        return ticksPerSecond
                * 60.0
                / ticksPerFlywheelRevolution;
    }

    private String velocityStatus() {
        if (!hasValidMotorProfile()) {
            return "CHECK MOTOR PROFILE";
        }

        if (!flywheelRunning) {
            return "STOPPED";
        }

        if (!hasRpmTarget()) {
            return coordinateMode || activeShotZone != null
                    ? "NO ZONE CALIBRATION"
                    : "WAITING FOR PINPOINT / VALID ZONE";
        }

        if (velocityLimited) {
            return "AT HUB COMMAND LIMIT";
        }

        if (!fullShotSpeed) {
            return "STANDBY RPM";
        }

        return isReadyToFeed()
                ? "READY TO FEED"
                : "WAITING FOR SHOT RPM";
    }

    private void applyOutput() {
        if (velocityControl) {
            double selectedRpm = fullShotSpeed
                    ? targetRpm
                    : Math.max(
                    0,
                    targetRpm - STANDBY_RPM_OFFSET
            );

            long requestedTicksPerSecond =
                    flywheelRunning
                            && hasRpmTarget()
                            && hasValidMotorProfile()
                            ? Math.round(
                            selectedRpm
                                    * ticksPerFlywheelRevolution
                                    / 60.0
                    )
                            : 0;

            int hubLimit =
                    LynxSetMotorTargetVelocityCommand
                            .apiVelocityLast;

            velocityLimited =
                    requestedTicksPerSecond > hubLimit;

            commandedTicksPerSecond = (int) Math.min(
                    requestedTicksPerSecond,
                    hubLimit
            );

            flywheelMotor.setVelocity(
                    commandedTicksPerSecond
            );

            return;
        }

        flywheelMotor.setPower(
                flywheelRunning
                        ? powerPercent / 100.0
                        : 0.0
        );
    }
}
