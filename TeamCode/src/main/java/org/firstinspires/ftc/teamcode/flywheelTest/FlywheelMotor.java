
package org.firstinspires.ftc.teamcode.flywheelTest;

import com.qualcomm.hardware.lynx.commands.core.LynxSetMotorTargetVelocityCommand;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.intakeTest.TransferLoad;

public class FlywheelMotor {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final float TRIGGER_RELEASE_THRESHOLD = 0.4f;
    private static final int POWER_STEP_PERCENT = 5;

    private static final double STANDBY_RPM_OFFSET = 150;
    private static final double OPEN_STOPPER_BOOST_RPM = 25;
    private static final long STOPPER_BOOST_DELAY_NANOS = 750_000_000L;
    private static final double TELEOP_STOPPER_BOOST_RPM = 100;
    private static final double ALLIANCE_SHOT_RPM_REDUCTION = 50;
    private static final double ALLIANCE_RPM_REFERENCE_VOLTS = 13.0;
    private static final double MIN_FEEDFORWARD_VOLTS = 10.0;
    private static final double FEEDFORWARD_VOLTAGE_STEP = 0.10;
    private static final long ALLIANCE_TWO_BALL_BOOST_DELAY_NANOS = 50_000_000L;
    private static final double ALLIANCE_TWO_BALL_BOOST_RPM = 25;
    private static final long ALLIANCE_HEAVY_BOOST_DELAY_NANOS = 300_000_000L;
    private static final double ALLIANCE_HEAVY_BOOST_RPM = 50;
    private static final double ALLIANCE_HEAVY_OFF_CENTER_REDUCTION_RPM = 25;
    private static final double FRONT_SHOT_ONE_BALL_RPM = 2000;
    private static final long TELEOP_STOPPER_BOOST_DELAY_NANOS = 200_000_000L;
    private static final long HEAT_MAP_BOOST_DELAY_NANOS = 500_000_000L;
    private static final double HEAT_MAP_OPEN_STOPPER_BOOST_RPM = 25;
    private static final double TWO_BALL_RPM_OFFSET = 25;
    private static final double HEAVY_LOAD_RPM_REDUCTION = 50;
    private static final double HEAVY_LOAD_FALLBACK_REDUCTION_RPM = 25;
    public static final int MAX_SHOT_RPM = 3000;

    private static final double FEED_RPM_TOLERANCE = 75;
    private static final double FEED_RPM_RELEASE_TOLERANCE = 125;
    private static final long FEED_SETTLE_NANOS = 100_000_000L;
    private static final long MAX_FEED_SAMPLE_GAP_NANOS = 100_000_000L;

    // Distance-based RPM fallback. Includes the 25 RPM across-the-field reduction.
    private static final double MIN_PLANNER_DISTANCE_INCHES = 17.48;
    private static final double MAX_PLANNER_DISTANCE_INCHES = 89.84;
    private static final double RPM_INTERCEPT = 1888;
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

    private static final Alliance DEFAULT_DISTANCE_ALLIANCE =
            Alliance.BLUE;

    // Shot heat map, Sheet1. Columns: 1 ball, 2 balls, 3 balls, 4 balls.
    // B3, B5, and B6 are sheet estimates. B1 uses distance fallback.
    private static final double[][] ZONE_RPM = {
            {2225, 2425, 2500, 2540}, // A1
            {2150, 2300, 2325, 2300}, // A2
            {2125, 2275, 2300, 2300}, // A3
            {2150, 2300, 2325, 2300}, // A4
            {2200, 2500, 2600, 2600}, // A5
            {2325, 2675, 2700, 2800}, // A6
            {Double.NaN, Double.NaN, Double.NaN, Double.NaN}, // B1
            {2050, 2250, 2350, 2450}, // B2
            {2100, 2250, 2300, 2400}, // B3
            {2050, 2250, 2350, 2450}, // B4
            {2100, 2450, 2550, 2550}, // B5
            {2300, 2650, 2600, 2750}  // B6
    };

    // End RPM for the legacy timed lookup. Use explicit range endpoints first.
    // Treat the sheet's qualitative "increase" notes as +25 RPM.
    private static final double[][] ZONE_END_RPM = {
            {2225, 2425, 2500, 2550}, // A1
            {2150, 2300, 2325, 2300}, // A2
            {2125, 2275, 2300, 2300}, // A3
            {2150, 2300, 2325, 2300}, // A4
            {2200, 2525, 2625, 2625}, // A5
            {2325, 2675, 2700, 2800}, // A6
            {Double.NaN, Double.NaN, Double.NaN, Double.NaN}, // B1
            {2050, 2275, 2375, 2475}, // B2
            {2100, 2250, 2300, 2400}, // B3
            {2050, 2275, 2375, 2475}, // B4
            {2100, 2450, 2550, 2550}, // B5
            {2300, 2650, 2600, 2750}  // B6
    };

    enum ShotLoad {
        EMPTY("0 balls (1-ball RPM)", 0),
        ONE("1 ball", 1),
        TWO("2 balls", 2),
        THREE("3 balls", 3),
        FOUR("4 balls", 4),
        UNKNOWN("Unavailable (4-ball preset)", 4);

        final String label;
        private final int ballCount;

        ShotLoad(String label, int ballCount) {
            this.label = label;
            this.ballCount = ballCount;
        }

        double rpm(ShotZone zone) {
            return rpmForZone(zone, ballCount);
        }

        double boostRpm(ShotZone zone) {
            return postOpenBoostRpm(zone, ballCount);
        }
    }

    // Motor configuration.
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
    private boolean standbyEnabled = true;
    private long nextAllianceLogNanos;
    private double appliedFeedforwardVolts = ALLIANCE_RPM_REFERENCE_VOLTS;
    private int commandedTicksPerSecond;
    private boolean velocityLimited;

    private long withinShotSpeedSince = -1;
    private long lastFeedSampleNanos = -1;
    private long stopperOpenSince = -1;
    private boolean readyToFeed;

    // Coordinate calibration state.
    private ShotZone activeShotZone;
    private final Alliance alliance;
    private HiveSide activeHiveSide;

    private final boolean heatMapEnabled;
    private boolean usingDistanceFallback;
    private boolean usingFloorRangeModel;
    private boolean coordinateMode;

    private double fieldX = Double.NaN;
    private double fieldY = Double.NaN;

    private double heldHeatMapRpm = Double.NaN;
    private ShotLoad activeShotLoad = ShotLoad.UNKNOWN;
    private double heldMeasuredRpm = Double.NaN;
    private double measuredShotDistance = Double.NaN;
    private boolean measuredDistanceMode;
    private long lastTuningLogNanos;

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

        return new FlywheelMotor(hardwareMap, Alliance.valueOf(selectedAlliance.name()));
    }

    public FlywheelMotor(HardwareMap hardwareMap, Alliance alliance) {
        this(hardwareMap, false, true, java.util.Objects.requireNonNull(alliance, "alliance"));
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
        this(hardwareMap, adjustablePower, velocityControl, null);
    }

    private FlywheelMotor(HardwareMap hardwareMap, boolean adjustablePower,
                          boolean velocityControl, Alliance alliance) {
        this.alliance = alliance;
        this.heatMapEnabled = alliance != null;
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
        motorSpecified = !MotorConfigurationType.getUnspecifiedMotorType().getXmlTag()
                .equals(motorType.getXmlTag());

        // The pollenFlywheel port uses a 1:1 Yellow Jacket regardless of the configured gearing.
        // Clone the assigned profile so the encoder settings apply only to this motor.
        if (velocityControl && motorSpecified) {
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

        flywheelMotor.setMode(
                velocityControl
                        ? DcMotor.RunMode.RUN_USING_ENCODER
                        : DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        applyOutput();
        if (velocityControl && PollenFlywheelSettings.USE_CUSTOM_PIDF) {
            setVelocityPidf(new PIDFCoefficients(PollenFlywheelSettings.P,
                    PollenFlywheelSettings.I, PollenFlywheelSettings.D, PollenFlywheelSettings.F));
        }
    }

    private void updateTrigger(Gamepad gamepad) {
        if (gamepad.left_trigger >= TRIGGER_THRESHOLD) {
            if (!lastPress) flywheelRunning = !flywheelRunning;
            lastPress = true;
        } else if (gamepad.left_trigger <= TRIGGER_RELEASE_THRESHOLD) {
            lastPress = false;
        }
    }

    public void update(Gamepad gamepad) {
        updateTrigger(gamepad);

        if (adjustablePower) {
            updateSelectedPower(gamepad);
        }

        applyOutput();
    }

    public void updateForDistance(Gamepad gamepad, double distanceInches, boolean stopperOpen) {
        updateTrigger(gamepad);
        updateForDistance(distanceInches, gamepad.circle, stopperOpen);
    }

    public void updateForTracking(Gamepad gamepad, Pose2D pose, HiveSide side,
                                  double distanceInches, double transferAmps, boolean stopperOpen) {
        updateForTrackingWithBallCount(gamepad, pose, side, distanceInches,
                TransferLoad.estimateBallCount(transferAmps), Double.NaN, stopperOpen);
    }

    public void updateForTrackingWithBallCount(Gamepad gamepad, Pose2D pose, HiveSide side,
                                               double distanceInches, int ballCount, boolean stopperOpen) {
        updateForTrackingWithBallCount(gamepad, pose, side, distanceInches, ballCount, Double.NaN, stopperOpen);
    }

    public void updateForTracking(Gamepad gamepad, Pose2D pose, HiveSide side, double distanceInches) {
        updateForTracking(gamepad, pose, side, distanceInches, Double.NaN);
    }

    public void updateForTracking(Gamepad gamepad, Pose2D pose, HiveSide side,
                                  double distanceInches, double supplyVolts) {
        updateForTrackingWithBallCount(gamepad, pose, side, distanceInches, -1, supplyVolts);
    }

    public void updateForTrackingWithBallCount(Gamepad gamepad, Pose2D pose, HiveSide side,
                                               double distanceInches, int ballCount, double supplyVolts) {
        updateForTrackingWithBallCount(gamepad, pose, side, distanceInches, ballCount, supplyVolts, false);
    }

    public void updateForTrackingWithBallCount(Gamepad gamepad, Pose2D pose, HiveSide side,
                                               double distanceInches, int ballCount, double supplyVolts,
                                               boolean stopperOpen) {
        updateTrigger(gamepad);
        updateTrackedRpm(pose, side, distanceInches, shotLoadForBallCount(ballCount),
                gamepad.circle, stopperOpen, false);
    }

    public void updateForAllianceTeleOp(Gamepad gamepad, Pose2D pose, HiveSide side,
                                       double distanceInches, int ballCount, double supplyVolts,
                                       boolean stopperOpen) {
        updateForAlliance(gamepad, pose, side, distanceInches, ballCount, supplyVolts, stopperOpen);
    }

    public void updateForAllianceAutonomous(Gamepad gamepad, Pose2D pose, HiveSide side,
                                            double distanceInches, int ballCount, double supplyVolts,
                                            boolean stopperOpen) {
        updateForAlliance(gamepad, pose, side, distanceInches, ballCount, supplyVolts, stopperOpen);
    }

    private void updateForAlliance(Gamepad gamepad, Pose2D pose, HiveSide side,
                                   double distanceInches, int ballCount, double supplyVolts,
                                   boolean stopperOpen) {
        standbyEnabled = false;
        updateTrigger(gamepad);
        ShotLoad load = ballCount < 0 || ballCount > 4 ? ShotLoad.ONE : shotLoadForBallCount(ballCount);
        updateAllianceFeedforward(supplyVolts);
        updateTrackedRpm(pose, side, distanceInches, load,
                gamepad.circle, stopperOpen, true);
        long now = System.nanoTime();
        if (flywheelRunning && now >= nextAllianceLogNanos) {
            nextAllianceLogNanos = now + 200_000_000L;
            RobotLog.ii("PollenAllianceRPM",
                    "alliance=%s range_in=%.1f count=%d preset=%s model=%b fallback=%b base=%.0f target=%.0f cmd=%.0f measured=%.0f hub_v=%.2f stopper=%b",
                    alliance, distanceInches, ballCount, activeShotLoad, usingFloorRangeModel, usingDistanceFallback,
                    baseShotRpm, targetRpm, toFlywheelRpm(commandedTicksPerSecond),
                    toFlywheelRpm(flywheelMotor.getVelocity()), supplyVolts, stopperOpen);
        }
    }

    private void updateAllianceFeedforward(double supplyVolts) {
        if (!PollenFlywheelSettings.USE_CUSTOM_PIDF || !Double.isFinite(supplyVolts) || supplyVolts <= 0) return;
        double voltage = Math.max(MIN_FEEDFORWARD_VOLTS, Math.min(ALLIANCE_RPM_REFERENCE_VOLTS, supplyVolts));
        if (voltage == appliedFeedforwardVolts || (voltage != ALLIANCE_RPM_REFERENCE_VOLTS
                && Math.abs(voltage - appliedFeedforwardVolts) < FEEDFORWARD_VOLTAGE_STEP)) return;

        // Scale the motor effort feedforward and keep the encoder speed target in physical RPM.
        setVelocityPidf(new PIDFCoefficients(PollenFlywheelSettings.P, PollenFlywheelSettings.I,
                PollenFlywheelSettings.D, PollenFlywheelSettings.F * ALLIANCE_RPM_REFERENCE_VOLTS / voltage));
        appliedFeedforwardVolts = voltage;
    }

    /** Call each loop while using automatic tracked RPM in autonomous. */
    public void updateForTracking(Pose2D pose, HiveSide side, double distanceInches,
                                  double transferAmps, boolean feedRequested, boolean stopperOpen) {
        if (!heatMapEnabled) {
            throw new IllegalStateException("Tracked RPM requires an alliance.");
        }
        updateTrackedRpm(pose, side, distanceInches, shotLoadForCurrent(transferAmps),
                feedRequested, stopperOpen, false);
    }

    private void updateTrackedRpm(Pose2D pose, HiveSide side, double distanceInches,
                                  ShotLoad estimatedLoad, boolean feedRequested,
                                  boolean stopperOpen, boolean allianceTeleOp) {
        double rpmReduction = allianceTeleOp ? ALLIANCE_SHOT_RPM_REDUCTION : 0;
        double loadRpmOffset = 0;
        if (allianceTeleOp) {
            // Alliance starting targets follow R-175, R-80, R+15, R+110 for one through four balls.
            switch (estimatedLoad) {
                case TWO: loadRpmOffset = 20; break;
                case THREE: loadRpmOffset = 115; break;
                case FOUR: loadRpmOffset = 210; break;
                default: loadRpmOffset = -75; break;
            }
        }
        fieldX = pose == null ? Double.NaN : officialXFromPinpoint(pose.getY(DistanceUnit.INCH));
        fieldY = pose == null ? Double.NaN : officialYFromPinpoint(pose.getX(DistanceUnit.INCH));
        coordinateMode = pose != null && Double.isFinite(fieldX) && Double.isFinite(fieldY)
                && Double.isFinite(pose.getHeading(AngleUnit.RADIANS));
        if (usesMeasuredShotCurve()) {
            boolean valid = coordinateMode && isOnField(fieldX, fieldY) && side != null;
            double measuredReduction = allianceTeleOp
                    ? 270 - 95 * Math.max(1, estimatedLoad.ballCount)
                    : rpmReduction - loadRpmOffset;
            updateMeasuredShot(valid ? side : null, valid ? distanceInches : Double.NaN,
                    feedRequested, measuredReduction);
            return;
        }
        // Hold the selected RPM until the driver releases feed.
        if (!feedRequested || !flywheelRunning) {
            heldHeatMapRpm = Double.NaN;
        }
        boolean shotHeld = Double.isFinite(heldHeatMapRpm);
        if ((!coordinateMode || side == null) && !shotHeld) {
            // A brief pose dropout can only interrupt an unlatched shot.
            activeHiveSide = null;
            activeShotZone = null;
            usingDistanceFallback = false;
            usingFloorRangeModel = false;
            applyRpmRequest(feedRequested, Double.NaN, false);
            return;
        }
        double rpm = heldHeatMapRpm;
        if (!shotHeld) {
            if (side != activeHiveSide) clearFeedReadiness();
            activeHiveSide = side;
            activeShotZone = zoneForCoordinates(fieldX, fieldY, alliance, side);
            activeShotLoad = estimatedLoad;
            boolean twoBalls = !allianceTeleOp && activeShotLoad == ShotLoad.TWO;
            boolean heavyLoad = !allianceTeleOp && activeShotLoad.ballCount >= 3;
            rpm = rpmForCoordinates(fieldX, fieldY, alliance, side, twoBalls ? 2 : 1);
            double inferredRpm = PollenFlywheelSettings.FLOOR_INFERRED_SHOTS.rpmAt(distanceInches);
            usingFloorRangeModel = isOnField(fieldX, fieldY) && Double.isFinite(inferredRpm);
            if (usingFloorRangeModel) {
                double oneBallRpm = rpmForCoordinates(fieldX, fieldY, alliance, side, 1);
                double twoBallAdjustment = twoBalls && Double.isFinite(rpm) && Double.isFinite(oneBallRpm)
                        ? rpm - oneBallRpm : 0;
                rpm = inferredRpm + twoBallAdjustment;
            }
            usingDistanceFallback = !Double.isFinite(rpm);
            if (usingDistanceFallback) {
                rpm = rpmForDistance(distanceInches);
                if (heavyLoad) rpm -= HEAVY_LOAD_FALLBACK_REDUCTION_RPM;
            } else if (twoBalls) {
                rpm += TWO_BALL_RPM_OFFSET;
            }
            if (heavyLoad) rpm -= HEAVY_LOAD_RPM_REDUCTION;
            if (allianceTeleOp && isOnField(fieldX, fieldY) && Double.isFinite(distanceInches)) {
                double hiveX = alliance == Alliance.BLUE ? 12.76 : -12.76;
                double lateralInches = Math.abs(fieldY - hiveX);
                double lateralWeight = Math.max(0, Math.min(1, (36 - lateralInches) / 18));
                double rangeWeight = Math.max(0, Math.min(1, (65 - distanceInches) / 20));
                // Cap near-HIVE speed and blend back to the calibrated targets toward the corners.
                rpm = mixRpm(rpm, Math.min(rpm, FRONT_SHOT_ONE_BALL_RPM + rpmReduction),
                        lateralWeight * rangeWeight);
                if (activeShotLoad.ballCount >= 3) {
                    rpm -= ALLIANCE_HEAVY_OFF_CENTER_REDUCTION_RPM * (1 - lateralWeight);
                }
            }
            if (allianceTeleOp) {
                rpm += loadRpmOffset - 50;
            }
            if (feedRequested && flywheelRunning) {
                heldHeatMapRpm = rpm;
            }
        }

        // Hold the map lookup during the feed.
        boolean heavyBurst = activeShotLoad.ballCount >= 3;
        boolean boostOpen = stopperOpen && (allianceTeleOp
                ? activeShotLoad.ballCount >= 2 : heavyBurst && !usingDistanceFallback);
        long boostDelay = !allianceTeleOp ? HEAT_MAP_BOOST_DELAY_NANOS
                : heavyBurst ? ALLIANCE_HEAVY_BOOST_DELAY_NANOS : ALLIANCE_TWO_BALL_BOOST_DELAY_NANOS;
        double boostRpm = !allianceTeleOp ? HEAT_MAP_OPEN_STOPPER_BOOST_RPM
                : heavyBurst ? ALLIANCE_HEAVY_BOOST_RPM : ALLIANCE_TWO_BALL_BOOST_RPM;
        if (allianceTeleOp && heavyBurst) {
            boostDelay = ALLIANCE_HEAVY_BOOST_DELAY_NANOS;
            boostRpm = ALLIANCE_HEAVY_BOOST_RPM;
        }
        applyRpmRequest(feedRequested, rpm - rpmReduction, boostOpen,
                boostDelay, boostRpm);
    }

    public static double officialXFromPinpoint(
            double pinpointY
    ) {
        // Sheet columns run left (Audience) to right (Back).
        return FIELD_HALF_INCHES - pinpointY;
    }

    public static double officialYFromPinpoint(
            double pinpointX
    ) {
        // The sheet puts Blue above Red. In the shared pose Blue has the larger X.
        return pinpointX - FIELD_HALF_INCHES;
    }

    public void updateForRpm(
            Gamepad gamepad,
            double rpm,
            boolean stopperOpen
    ) {
        updateTrigger(gamepad);
        updateFixedRpm(rpm, gamepad.circle, stopperOpen,
                TELEOP_STOPPER_BOOST_DELAY_NANOS, TELEOP_STOPPER_BOOST_RPM);
    }

    public void updateForCalibration(Gamepad gamepad, double rpm) {
        updateTrigger(gamepad);
        updateForCalibration(rpm);
    }

    public void updateForCalibration(double rpm) {
        applyRpmRequest(true, rpm, false);
    }

    /** Call each loop. Request feed to spin up to full shot RPM before opening the stopper. */
    public void updateForRpm(double rpm, boolean feedRequested, boolean stopperOpen) {
        if (!velocityControl) {
            throw new IllegalStateException("RPM control requires encoder mode.");
        }
        updateFixedRpm(rpm, feedRequested, stopperOpen);
    }

    public void updateForDistance(double distanceInches, boolean feedRequested, boolean stopperOpen) {
        if (!velocityControl) {
            throw new IllegalStateException("RPM control requires encoder mode.");
        }
        if (usesMeasuredShotCurve()) {
            coordinateMode = false;
            updateMeasuredShot(null, distanceInches, feedRequested, 0);
        } else {
            updateFixedRpm(rpmForDistance(distanceInches), feedRequested, stopperOpen);
        }
    }

    public static boolean usesMeasuredShotCurve() {
        return PollenFlywheelSettings.MEASURED_SHOTS.isConfigured();
    }

    private void updateMeasuredShot(HiveSide side, double distanceInches,
                                    boolean feedRequested, double rpmReduction) {
        measuredDistanceMode = true;
        measuredShotDistance = distanceInches;
        double calibratedRpm = PollenFlywheelSettings.MEASURED_SHOTS.rpmAt(distanceInches);
        if (!feedRequested || !flywheelRunning || !Double.isFinite(calibratedRpm) || side != activeHiveSide) {
            heldMeasuredRpm = Double.NaN;
        }
        if (side != activeHiveSide) clearFeedReadiness();
        activeHiveSide = side;
        activeShotZone = null;
        double rpm = Double.isFinite(heldMeasuredRpm) ? heldMeasuredRpm : calibratedRpm;
        if (feedRequested && flywheelRunning) heldMeasuredRpm = rpm;
        applyRpmRequest(feedRequested, rpm - rpmReduction, false,
                STOPPER_BOOST_DELAY_NANOS, OPEN_STOPPER_BOOST_RPM);
    }

    private void updateFixedRpm(double rpm, boolean feedRequested, boolean stopperOpen) {
        updateFixedRpm(rpm, feedRequested, stopperOpen, STOPPER_BOOST_DELAY_NANOS, OPEN_STOPPER_BOOST_RPM);
    }

    private void updateFixedRpm(double rpm, boolean feedRequested, boolean stopperOpen,
                                long boostDelayNanos, double boostRpm) {
        measuredDistanceMode = false;
        usingFloorRangeModel = false;
        usingDistanceFallback = false;
        heldHeatMapRpm = Double.NaN;
        heldMeasuredRpm = Double.NaN;
        activeShotZone = null;
        coordinateMode = false;
        activeHiveSide = null;

        applyRpmRequest(feedRequested, rpm, stopperOpen, boostDelayNanos, boostRpm);
    }

    public void updateForZone(
            Gamepad gamepad,
            ShotZone zone,
            boolean stopperOpen
    ) {
        coordinateMode = false;
        activeHiveSide = null;
        updateZoneRequest(gamepad, zone, ShotLoad.ONE.rpm(zone));
    }

    private void updateZoneRequest(Gamepad gamepad, ShotZone zone, double rpm) {
        if (!velocityControl) {
            throw new IllegalStateException(
                    "Zone control requires encoder RPM mode."
            );
        }

        measuredDistanceMode = false;
        heldMeasuredRpm = Double.NaN;
        heldHeatMapRpm = Double.NaN;
        updateTrigger(gamepad);

        usingDistanceFallback = false;
        activeShotZone = zone;
        activeShotLoad = ShotLoad.ONE;
        applyRpmRequest(gamepad.circle, rpm, false);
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

        int row = officialRow(blueBackX);       // Far-right A strip, then B immediately to its left.
        int column = officialColumn(blueBackY); // Zone 1 on top, zone 6 at the bottom.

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
        return interpolateMap(ZONE_RPM, xInches, yInches, alliance, side, balls);
    }

    public static double endRpmForCoordinates(double xInches, double yInches,
                                              Alliance alliance, HiveSide side, int balls) {
        return interpolateMap(ZONE_END_RPM, xInches, yInches, alliance, side, balls);
    }

    public static double endRpmForZone(ShotZone zone, int balls) {
        if (zone == null || balls < 0 || balls > 4) return Double.NaN;
        return ZONE_END_RPM[zone.ordinal()][Math.max(1, balls) - 1];
    }

    private static double interpolateMap(double[][] table, double x, double y,
                                         Alliance alliance, HiveSide side, int balls) {
        if (balls < 0 || balls > 4 || zoneForCoordinates(x, y, alliance, side) == null) {
            return Double.NaN;
        }
        // Reflect into the same blue-back frame used by zoneForCoordinates.
        double blueBackX = side == HiveSide.AUDIENCE ? -x : x;
        double blueBackY = alliance == Alliance.RED ? -y : y;
        // A centers: x=-60; B centers: x=-36. Zone 1 y=+60, zone 6 y=-60.
        double strip = Math.max(0, Math.min(1, (blueBackX + 60) / TILE_INCHES));
        double number = Math.max(0, Math.min(5, (60 - blueBackY) / TILE_INCHES));
        int lo = (int) Math.floor(number);
        int hi = Math.min(5, lo + 1);
        double fraction = number - lo;
        int load = Math.max(1, balls) - 1;
        double a = mixRpm(table[lo][load], table[hi][load], fraction);
        // B1 is N/A in the sheet. Estimate its interpolation anchor from B2,
        // the nearest measured B-strip point. Keep the direct B1 preset N/A.
        double bLo = table[6 + (lo == 0 ? 1 : lo)][load];
        double bHi = table[6 + (hi == 0 ? 1 : hi)][load];
        double b = mixRpm(bLo, bHi, fraction);
        return mixRpm(a, b, strip);
    }

    private static double mixRpm(double a, double b, double weight) {
        return a + (b - a) * weight;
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
                rpmForCoordinates(xInches, yInches, alliance, side, ShotLoad.ONE.ballCount)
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

    // RPM and stopper readiness control.
    private void applyRpmRequest(
            boolean feedRequested,
            double rpm,
            boolean boostOpen
    ) {
        applyRpmRequest(feedRequested, rpm, boostOpen, STOPPER_BOOST_DELAY_NANOS, OPEN_STOPPER_BOOST_RPM);
    }

    private void applyRpmRequest(boolean feedRequested, double rpm, boolean boostOpen,
                                 long boostDelayNanos, double boostRpm) {
        fullShotSpeed = feedRequested;
        long now = System.nanoTime();
        double previousBaseShotRpm = baseShotRpm;
        baseShotRpm = Double.isFinite(rpm) && rpm >= 0
                ? Math.min(MAX_SHOT_RPM, rpm)
                : Double.NaN;
        if (!fullShotSpeed || !flywheelRunning || !boostOpen || !Double.isFinite(baseShotRpm)) {
            stopperOpenSince = -1;
        } else if (stopperOpenSince == -1) {
            stopperOpenSince = now;
        }

        double tunedRpm = stopperOpenSince != -1 && now - stopperOpenSince >= boostDelayNanos
                && baseShotRpm > 0
                ? baseShotRpm + boostRpm
                : baseShotRpm;
        targetRpm = Math.min(MAX_SHOT_RPM, tunedRpm);

        applyOutput();

        if (Double.compare(previousBaseShotRpm, baseShotRpm) != 0
                || (lastFeedSampleNanos != -1 && now - lastFeedSampleNanos >= MAX_FEED_SAMPLE_GAP_NANOS)) {
            clearFeedReadiness();
        }
        lastFeedSampleNanos = now;

        boolean canFeed =
                fullShotSpeed
                        && flywheelRunning
                        && hasValidMotorProfile()
                        && !velocityLimited
                        && targetRpm > FEED_RPM_RELEASE_TOLERANCE;

        // Once ready, use a larger release tolerance.
        // The small post-opening RPM change does not automatically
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

            clearFeedReadiness();

        } else if (!readyToFeed) {

            if (withinShotSpeedSince == -1) {
                withinShotSpeedSince = now;
            }

            readyToFeed =
                    now - withinShotSpeedSince
                            >= FEED_SETTLE_NANOS;
        }
    }

    private void clearFeedReadiness() {
        withinShotSpeedSince = -1;
        readyToFeed = false;
    }

    static double postOpenBoostRpm(ShotZone zone, int balls) {
        if (zone == null) return OPEN_STOPPER_BOOST_RPM;
        double start = rpmForZone(zone, balls);
        double end = endRpmForZone(zone, balls);
        return Double.isFinite(start) && Double.isFinite(end) ? end - start : 0;
    }

    static ShotLoad shotLoadForCurrent(double amps) {
        return shotLoadForBallCount(TransferLoad.estimateBallCount(amps));
    }

    private static ShotLoad shotLoadForBallCount(int count) {
        switch (count) {
            case 0: return ShotLoad.EMPTY;
            case 1: return ShotLoad.ONE;
            case 2: return ShotLoad.TWO;
            case 3: return ShotLoad.THREE;
            case 4: return ShotLoad.FOUR;
            default: return ShotLoad.UNKNOWN;
        }
    }

    public boolean isRunning() {
        return flywheelRunning;
    }

    public boolean isReadyToFeed() {
        return flywheelRunning && readyToFeed;
    }

    public static boolean isBeyondCalibratedRange(
            double distanceInches
    ) {
        if (usesMeasuredShotCurve()) {
            return Double.isFinite(distanceInches)
                    && !Double.isFinite(PollenFlywheelSettings.MEASURED_SHOTS.rpmAt(distanceInches));
        }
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

    public void addShotSelectionTelemetry(Telemetry telemetry) {
        if (measuredDistanceMode) {
            telemetry.addData("Shot RPM selection",
                    hasRpmTarget() ? String.format("Measured curve / %.0f RPM", targetRpm)
                            : Double.isFinite(measuredShotDistance)
                            ? "Outside measured range" : "Waiting for pose and CELL");
        } else if (!hasRpmTarget()) {
            telemetry.addData("Shot RPM selection", "Waiting for target");
        } else if (usingFloorRangeModel) {
            telemetry.addData("Shot RPM selection", "Floor-range model / %.0f RPM", targetRpm);
        } else if (usingDistanceFallback) {
            telemetry.addData("Shot RPM selection", "Distance fallback / %.0f RPM", targetRpm);
        } else if (activeShotZone != null) {
            telemetry.addData("Shot RPM selection", "Heat map %s / %.0f RPM", activeShotZone, targetRpm);
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine(
                "Flywheel: left trigger toggles on/off."
        );

        if (heatMapEnabled) {
            telemetry.addData(
                    "Flywheel RPM source",
                    measuredDistanceMode ? "Measured distance curve" : usingFloorRangeModel
                            ? "Floor-range model" : usingDistanceFallback
                            ? "Legacy distance curve (fallback)"
                            : "Heat map"
            );

            telemetry.addData(
                    "Flywheel selected alliance",
                    alliance
            );
        }

        if (coordinateMode) {
            telemetry.addData(
                    "Flywheel lookup frame (in)",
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

        if (!measuredDistanceMode && (coordinateMode || activeShotZone != null)) {
            telemetry.addData(
                    "Blue-back calibration zone",
                    activeShotZone == null
                            ? "OUTSIDE MAP"
                            : activeShotZone
            );

            telemetry.addData(
                    "RPM load preset",
                    usingDistanceFallback ? "Distance fallback" : activeShotLoad.label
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
                            : measuredDistanceMode ? "No measured RPM for range"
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
        if (heatMapEnabled) {
            telemetry.addData(
                    "Flywheel selected alliance",
                    alliance
            );

            telemetry.addData(
                    "Flywheel RPM source",
                    usesMeasuredShotCurve() ? "Measured distance curve" : "Floor-range model / heat map"
            );
        }

        if (velocityControl) {
            if (PollenFlywheelSettings.USE_CUSTOM_PIDF) {
                telemetry.addData("Configured flywheel PIDF", "P %.2f / I %.2f / D %.2f / F %.2f",
                        PollenFlywheelSettings.P, PollenFlywheelSettings.I,
                        PollenFlywheelSettings.D, PollenFlywheelSettings.F);
            }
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

    public PIDFCoefficients getVelocityPidf() {
        return flywheelMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setVelocityPidf(PIDFCoefficients gains) {
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, gains);
    }

    public void logTuningSample(long startNanos, double supplyVolts, boolean stopperOpen) {
        long now = System.nanoTime();
        if (now - lastTuningLogNanos < 20_000_000L) return;
        lastTuningLogNanos = now;
        RobotLog.ii("PollenFlywheel", "t_ms=%.1f cmd_rpm=%.1f measured_rpm=%.1f hub_v=%.2f stopper=%b",
                (now - startNanos) / 1e6, toFlywheelRpm(commandedTicksPerSecond),
                toFlywheelRpm(flywheelMotor.getVelocity()), supplyVolts, stopperOpen);
    }

    public void stop() {
        flywheelRunning = false;
        stopperOpenSince = -1;

        clearFeedReadiness();
        lastFeedSampleNanos = -1;

        heldHeatMapRpm = Double.NaN;
        heldMeasuredRpm = Double.NaN;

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
            if (measuredDistanceMode) {
                return Double.isFinite(measuredShotDistance) ? "OUTSIDE MEASURED RANGE" : "WAITING FOR RANGE";
            }
            return coordinateMode || activeShotZone != null
                    ? "NO ZONE CALIBRATION"
                    : "WAITING FOR PINPOINT / VALID ZONE";
        }

        if (velocityLimited) {
            return "AT HUB COMMAND LIMIT";
        }

        if (!fullShotSpeed && standbyEnabled) {
            return "STANDBY RPM";
        }

        return isReadyToFeed()
                ? "READY TO FEED"
                : String.format("WAITING FOR SHOT RPM (%+.0f RPM error)",
                toFlywheelRpm(flywheelMotor.getVelocity()) - targetRpm);
    }

    private void applyOutput() {
        if (velocityControl) {
            double selectedRpm = (fullShotSpeed || !standbyEnabled)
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
