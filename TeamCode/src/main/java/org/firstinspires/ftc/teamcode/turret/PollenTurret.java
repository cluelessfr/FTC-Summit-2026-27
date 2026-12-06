package org.firstinspires.ftc.teamcode.turret;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.List;
import java.util.Objects;

/** Tracks the raised HIVE opening for the selected alliance. */
public final class PollenTurret {
    private static final TrackingMode TRACKING_MODE = TrackingMode.COMBINED;
    private static final boolean USE_DYNAMIC_PINPOINT_AIM = false;
    private enum TrackingMode { PINPOINT_ONLY, LIMELIGHT_ONLY, COMBINED }
    private static final int PIPELINE = 0;
    private static final TurretServo.Calibration SERVO_CALIBRATION = TurretServo.POLLEN;
    static final double TRAVEL_DEGREES = SERVO_CALIBRATION.symmetricTravelDegrees();
    private static final double TRAVEL_ROUNDING_TOLERANCE_DEGREES = 1e-8;
    private static final double SETTLED_AIM_DEADBAND_DEGREES = 0.30;
    private static final double STEADY_MAP_AIM_DEADBAND_DEGREES = 0.05;
    private static final double STEADY_MAP_AIM_SECONDS = 0.15;
    private static final double MAP_MOTION_SAMPLE_DEGREES = 0.003;
    private static final int MAP_MOTION_CONFIRM_SAMPLES = 3;
    private static final double MAP_REVERSAL_ERROR_DEGREES = 3;
    private static final double MAP_REVERSAL_SPEED_DEGREES_PER_SECOND = 80;
    // Keep the proven loaded motion profile until shaft response is measured on the 25-4.
    private static final double SHAFT_SPEED = 360.0;
    private static final double SHAFT_ACCEL = 1800.0;
    private static final double SERVO_RESPONSE = 0.030; // Exposure estimate, not a datasheet travel time.
    // Estimate the moving shaft from recent commands around the existing 30 ms response.
    private static final double SERVO_EXPOSURE_HALF_WINDOW = 0.012;
    private static final double ROTATION_LEAD_SECONDS = 0.050;
    private static final double MAX_ROTATION_LEAD_DEGREES = 8;
    private static final double ROTATION_RATE_DEADBAND_DEGREES_PER_SECOND = 5;
    private static final double ROTATION_LEAD_START_DEGREES = 3;
    private static final double ROTATION_LEAD_FULL_DEGREES = 5;
    private static final double ROTATION_LEAD_STALE_SECONDS = 0.060;
    private static final double HOME_SETTLE_SECONDS = 0.65;
    private static final double CAMERA_PITCH_UP = Math.toRadians(77.5);
    private static final double CAMERA_YAW = 0;
    private static final double TURRET_PIVOT_HEIGHT_METERS = 0.21873;
    private static final double CAMERA_HEIGHT_ABOVE_EXIT_METERS = DistanceUnit.METER.fromInches(4);
    private static final Vector LENS_FROM_PIVOT = new Vector(-0.035, 0,
            PollenMapAim.LAUNCH_HEIGHT_METERS + CAMERA_HEIGHT_ABOVE_EXIT_METERS - TURRET_PIVOT_HEIGHT_METERS);
    // Estimate from the photo-test geometry, translated to the current Pinpoint reference.
    static final double TURRET_LEFT_OFFSET_MM = -31.96; // Negative means right.
    static final double TURRET_BACK_OFFSET_MM = 78.42; // Negative means forward.
    private static final Vector PIVOT = turretPivotOffset(TURRET_LEFT_OFFSET_MM, TURRET_BACK_OFFSET_MM);
    private static final Vector CAMERA_AIM_PIVOT = new Vector(0, 0, 0);
    private static final double CENTER = DistanceUnit.METER.fromInches(InitializePinpoint.FIELD_CENTER_INCHES);
    private static final double FIELD_HALF_DEADBAND_METERS = DistanceUnit.METER.fromInches(2);
    private static final double OPENING_HEIGHT = 1.457128;
    // CAD inner-rim centers, projected two inches into the raised CELL.
    static final double BLUE_HIVE_X_INCHES = 84.76;
    static final double BLUE_AUDIENCE_Y_INCHES = 57.28;
    static final double BLUE_OPPOSITE_Y_INCHES = 86.72;
    private static final double MAP_X_TRIM_INCHES = 0.50;
    private static final double MAP_Y_TRIM_INCHES = 1.25;
    private static final double MAP_SIDE_Y_TRIM_INCHES = 0.50;
    private static final double MAP_FULL_TRIM_Y_DISTANCE_INCHES = 18;
    private static final double MAP_ZERO_TRIM_Y_DISTANCE_INCHES = 38;
    private static final double CORNER_AIM_FADE_INCHES = 8;
    private static final double VISION_MIN_BLUE_X_INCHES = 66;
    private static final double VISION_MAX_BLUE_X_INCHES = 102;
    private static final double VISION_MIN_AUDIENCE_Y_INCHES = 18;
    private static final double VISION_MAX_AUDIENCE_Y_INCHES = 44;
    private static final double VISION_MIN_OPPOSITE_Y_INCHES = 100;
    private static final double VISION_MAX_OPPOSITE_Y_INCHES = 126;
    // Field CAD offsets from a printed tag center to the raised opening, in meters.
    private static final double[] AUDIENCE_TAG_TO_OPENING_X = {0.165354, 0.070104, -0.069596, -0.164846};
    private static final double UP_TAG_TO_OPENING_Y = 0.040825;
    private static final double DOWN_TAG_TO_OPENING_Y = -0.669019;
    private static final double UP_TAG_TO_OPENING_Z = 0.192307;
    private static final double DOWN_TAG_TO_OPENING_Z = 0.554995;
    private static final double UP_TAG_DOWN_TRIM_INCHES = 0.75;
    private static final double DOWN_TAG_DOWN_TRIM_INCHES = -0.75;
    private static final double TAG_SIDE_DOWN_TRIM_INCHES = 1.50;
    private static final double UP_TAG_SIDE_RIGHT_TRIM_INCHES = 0.50;
    private static final double DOWN_TAG_SIDE_RIGHT_TRIM_INCHES = 1.00;
    private static final double VISION_LOSS_SECONDS = 0.45;
    private static final double REMEMBER_SECONDS = 0.85;
    private static final double WRAP_POSE_GAP_SECONDS = 0.20;

    enum Source { HOLD, LIMELIGHT, LIMELIGHT_LAST_TAG, PINPOINT_LAST_TAG, PINPOINT_MAP }
    private enum OpeningSource { FIELD_HALF, DRIVER, LIMELIGHT }

    public enum Alliance {
        BLUE(BLUE_HIVE_X_INCHES, 38, 38, -0.25, -0.50, 0.0),
        RED(2 * InitializePinpoint.FIELD_CENTER_INCHES - BLUE_HIVE_X_INCHES, 30, 34, -0.25, 0.125, 0.25);

        private final double hiveXInches;
        private final int firstTagId;
        private final int firstAudienceTagId;
        private final double audienceYTrimInches;
        private final double oppositeCornerXTrimInches;
        private final double oppositeCornerYTrimInches;

        Alliance(double hiveXInches, int firstTagId, int firstAudienceTagId, double audienceYTrimInches,
                 double oppositeCornerXTrimInches, double oppositeCornerYTrimInches) {
            this.hiveXInches = hiveXInches;
            this.firstTagId = firstTagId;
            this.firstAudienceTagId = firstAudienceTagId;
            this.audienceYTrimInches = audienceYTrimInches;
            this.oppositeCornerXTrimInches = oppositeCornerXTrimInches;
            this.oppositeCornerYTrimInches = oppositeCornerYTrimInches;
        }

        Vector mapOpening(boolean audience) {
            return new Vector(DistanceUnit.METER.fromInches(hiveXInches),
                    DistanceUnit.METER.fromInches(openingYInches(audience)), OPENING_HEIGHT);
        }

        Vector mapAim(boolean audience, Vector pivot) {
            return USE_DYNAMIC_PINPOINT_AIM ? dynamicMapAim(audience, pivot) : mapOpening(audience);
        }

        Vector dynamicMapAim(boolean audience, Vector pivot) {
            Vector opening = mapOpening(audience);
            Vector regionalAim = regionalMapAim(audience, pivot, opening);
            Vector aim = PollenMapAim.withLauncherClearance(this == BLUE, audience, pivot, opening, regionalAim);
            if (audience) {
                double approachInches = DistanceUnit.METER.toInches(opening.y - pivot.y);
                double weight = clamp((approachInches - 8) / 8, 0, 1);
                return aim.plus(new Vector(0, DistanceUnit.METER.fromInches(weight * audienceYTrimInches), 0));
            }
            // Fade into the Opposite corner in the alliance's field frame.
            double xInches = DistanceUnit.METER.toInches(this == BLUE ? pivot.x : 2 * CENTER - pivot.x);
            double yInches = DistanceUnit.METER.toInches(pivot.y);
            double weight = clamp((48 - xInches) / CORNER_AIM_FADE_INCHES, 0, 1)
                    * clamp((yInches - 108) / CORNER_AIM_FADE_INCHES, 0, 1);
            return aim.plus(new Vector(DistanceUnit.METER.fromInches(weight * oppositeCornerXTrimInches),
                    DistanceUnit.METER.fromInches(weight * oppositeCornerYTrimInches), 0));
        }

        private Vector regionalMapAim(boolean audience, Vector pivot, Vector opening) {
            double yDistance = DistanceUnit.METER.toInches(Math.abs(pivot.y - opening.y));
            double weight = clamp((MAP_ZERO_TRIM_Y_DISTANCE_INCHES - yDistance)
                    / (MAP_ZERO_TRIM_Y_DISTANCE_INCHES - MAP_FULL_TRIM_Y_DISTANCE_INCHES), 0, 1);
            if (weight == 0) return opening;
            double distance = pivot.distance(opening);
            double side = distance > 0 ? Math.abs(pivot.x - opening.x) / distance : 0;
            double xTrim = this == BLUE ? -MAP_X_TRIM_INCHES : MAP_X_TRIM_INCHES;
            double yTrim = (audience ? -1 : 1) * (MAP_Y_TRIM_INCHES + MAP_SIDE_Y_TRIM_INCHES * side);
            return opening.plus(new Vector(DistanceUnit.METER.fromInches(weight * xTrim),
                    DistanceUnit.METER.fromInches(weight * yTrim), 0));
        }
    }

    private final TurretServo servo;
    private final Limelight3A camera;
    private final InitializePinpoint pinpoint;
    private final GoBildaPinpointDriver pedroPinpoint;
    private final Alliance alliance;
    private final Tracker tracker;
    private long frameId;
    private boolean cameraRelative;
    private double visionZoneEnteredAt = Double.POSITIVE_INFINITY;
    private double homeStarted;
    private double lastCameraTime = Double.NEGATIVE_INFINITY;
    private double lastCameraArrival = Double.NEGATIVE_INFINITY;
    private int rawTags;
    private double captureAge = Double.NaN;
    private String frameStatus = "Waiting";
    private double nextDiagnosticTime;
    private Source loggedSource;

    public PollenTurret(HardwareMap hardwareMap, InitializePinpoint pinpoint) {
        this(hardwareMap, pinpoint, Alliance.BLUE);
    }

    public PollenTurret(HardwareMap hardwareMap, InitializePinpoint pinpoint, Alliance alliance) {
        this(hardwareMap, pinpoint, null, alliance);
    }

    private PollenTurret(HardwareMap hardwareMap, InitializePinpoint pinpoint,
                         GoBildaPinpointDriver pedroPinpoint, Alliance alliance) {
        this.pinpoint = pinpoint;
        this.pedroPinpoint = pedroPinpoint;
        this.alliance = Objects.requireNonNull(alliance, "alliance");
        tracker = new Tracker(alliance);
        servo = new TurretServo(hardwareMap, SERVO_CALIBRATION);
        homeStarted = System.nanoTime() * 1e-9;
        camera = TRACKING_MODE == TrackingMode.PINPOINT_ONLY ? null : hardwareMap.tryGet(Limelight3A.class, "limelight");
    }

    /** Use the pose already read by the autonomous follower. */
    public static PollenTurret forAutonomous(HardwareMap hardwareMap, Alliance alliance) {
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class,
                Constants.localizerConfig.name.get());
        return new PollenTurret(hardwareMap, null, pinpoint, alliance);
    }

    public void start() {
        if (pinpoint != null) frameId = pinpoint.getPoseFrameId();
        if (camera != null) {
            camera.pipelineSwitch(PIPELINE);
            camera.start();
        }
    }

    /** The OpMode updates Pinpoint once before calling this method. */
    public void update() {
        double now = System.nanoTime() * 1e-9;
        Pose current = readPinpointPose();
        updateTracking(now, pinpoint.getPoseSampleNanos(), current);
    }

    /**
     * Call after follower.update() with the time just before that update.
     * Returns the same pose for flywheel RPM lookup, or null if Pinpoint is unavailable.
     */
    public Pose2D updateFromPedro(Follower follower, long sampleNanos) {
        Pose2D pose = null;
        double headingRateDegrees = Double.NaN;
        if (pedroPinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            com.pedropathing.math.Pose followerPose = follower.pose();
            pose = new Pose2D(Constants.localizerConfig.globalDistanceUnit.get(), followerPose.x(),
                    followerPose.y(), AngleUnit.RADIANS, followerPose.heading());
            headingRateDegrees = Math.toDegrees(follower.velocity().omega);
        }
        updateTracking(System.nanoTime() * 1e-9, sampleNanos, toTrackingPose(pose, headingRateDegrees));
        return pose;
    }

    private void updateTracking(double now, long sampleNanos, Pose current) {
        if (current != null && !current.valid()) current = null;
        boolean visionAllowed = camera != null && isInVisionZone(alliance, current);
        if (!visionAllowed) {
            visionZoneEnteredAt = Double.POSITIVE_INFINITY;
        } else if (!Double.isFinite(visionZoneEnteredAt)) {
            visionZoneEnteredAt = now;
        }
        boolean useCameraFrame = visionAllowed && TRACKING_MODE == TrackingMode.LIMELIGHT_ONLY;
        if (cameraRelative != useCameraFrame) {
            tracker.changeAimReference();
            cameraRelative = useCameraFrame;
        }
        tracker.record(sampleNanos * 1e-9, current);
        if (now - homeStarted < HOME_SETTLE_SECONDS) {
            tracker.step(now, null);
            frameStatus = "Homing";
            logTracking(now, current);
            return;
        }
        if (visionAllowed) {
            readCamera(now);
            if (cameraRelative) tracker.stepCameraOnly(now);
            else tracker.step(now, current);
        } else {
            rawTags = 0;
            captureAge = Double.NaN;
            if (current == null) frameStatus = "Waiting for Pinpoint pose";
            else if (TRACKING_MODE == TrackingMode.PINPOINT_ONLY) frameStatus = "Disabled";
            else if (camera == null) frameStatus = "Limelight missing";
            else frameStatus = "Outside vision zones";
            tracker.stepPinpointOnly(now, current);
        }
        double commandedAngle = servo.setAngleDegrees(tracker.command);
        tracker.recordServo(System.nanoTime() * 1e-9, commandedAngle);
        logTracking(now, current);
    }

    private Pose readPinpointPose() {
        if (frameId != pinpoint.getPoseFrameId()) {
            frameId = pinpoint.getPoseFrameId();
            resetPoseHistory();
        }
        return toTrackingPose(pinpoint.getPose(), pinpoint.getHeadingVelocityDegreesPerSecond());
    }

    /** Call after changing the follower's pose frame during an autonomous run. */
    public void resetPoseHistory() {
        visionZoneEnteredAt = Double.POSITIVE_INFINITY;
        tracker.clearPose();
    }

    private static Pose toTrackingPose(Pose2D pose, double headingRateDegrees) {
        return pose == null ? null : new Pose(pose.getX(DistanceUnit.METER),
                pose.getY(DistanceUnit.METER), pose.getHeading(AngleUnit.RADIANS),
                headingRateDegrees);
    }

    static boolean isInVisionZone(Alliance alliance, Pose pose) {
        if (pose == null || !pose.valid()) return false;
        double fieldWidth = 2 * InitializePinpoint.FIELD_CENTER_INCHES;
        double minX = alliance == Alliance.BLUE ? VISION_MIN_BLUE_X_INCHES : fieldWidth - VISION_MAX_BLUE_X_INCHES;
        double maxX = alliance == Alliance.BLUE ? VISION_MAX_BLUE_X_INCHES : fieldWidth - VISION_MIN_BLUE_X_INCHES;
        return withinFieldBounds(pose.x, minX, maxX)
                && (withinFieldBounds(pose.y, VISION_MIN_AUDIENCE_Y_INCHES, VISION_MAX_AUDIENCE_Y_INCHES)
                || withinFieldBounds(pose.y, VISION_MIN_OPPOSITE_Y_INCHES, VISION_MAX_OPPOSITE_Y_INCHES));
    }

    private static boolean withinFieldBounds(double meters, double minInches, double maxInches) {
        return meters >= DistanceUnit.METER.fromInches(minInches)
                && meters <= DistanceUnit.METER.fromInches(maxInches);
    }

    private void readCamera(double now) {
        LLResult result = camera == null ? null : camera.getLatestResult();
        if (result == null) {
            rawTags = 0;
            captureAge = Double.NaN;
            frameStatus = TRACKING_MODE == TrackingMode.PINPOINT_ONLY ? "Disabled"
                    : camera == null ? "Limelight missing" : "Waiting";
            return;
        }
        double timestamp = result.getTimestamp();
        double ageReadAt = System.nanoTime() * 1e-9;
        long stale = result.getStaleness();
        captureAge = captureAgeMillis(stale, result.getCaptureLatency(), result.getTargetingLatency());
        if (timestamp == lastCameraTime) {
            if (Double.isNaN(captureAge)) frameStatus = "Stale or invalid frame";
            return;
        }
        if (!Double.isFinite(timestamp) || (timestamp < lastCameraTime && now - lastCameraArrival < 0.5)) {
            frameStatus = "Out-of-order frame";
            return;
        }
        lastCameraTime = timestamp;
        lastCameraArrival = now;
        rawTags = 0;
        if (!result.isValid() || result.getPipelineIndex() != PIPELINE || Double.isNaN(captureAge)) {
            frameStatus = "Invalid, stale, or wrong pipeline";
            return;
        }
        double capture = ageReadAt - captureAge / 1000.0;
        Sample atCapture = tracker.sampleAt(capture);
        double servoAngle = tracker.servoAngleForExposure(capture);
        if (atCapture == null || !Double.isFinite(servoAngle) || capture < visionZoneEnteredAt) {
            frameStatus = "Waiting for tracking history";
            return;
        }
        boolean exposureInZone = isInVisionZone(alliance, atCapture.pose);
        if (!exposureInZone) {
            frameStatus = "Exposure outside vision zones";
            return;
        }
        List<FiducialResult> tags = result.getFiducialResults();
        Observation best = null;
        if (tags != null) {
            rawTags = tags.size();
            for (FiducialResult tag : tags) {
                Observation candidate = readTag(tag, cameraRelative ? null : atCapture.pose,
                        servoAngle, exposureInZone);
                if (candidate != null && candidate.closerThan(best)) best = candidate;
            }
        }
        if (best == null) {
            frameStatus = "No usable HIVE tags";
            return;
        }
        if (tracker.observe(best, capture)) {
            tracker.lastFieldAudience = atCapture.pose.y < CENTER;
            frameStatus = "Accepted";
        } else {
            frameStatus = tracker.wrapping ? "Sweep: keeping last target" : "Exposure already used or from sweep";
        }
    }

    static double captureAgeMillis(long staleMs, double captureMs, double targetingMs) {
        double total = staleMs + captureMs + targetingMs;
        return staleMs >= 0 && captureMs >= 0 && targetingMs >= 0 && total <= 150 ? total : Double.NaN;
    }

    private Observation readTag(FiducialResult tag, Pose pose, double turretDegrees, boolean regionalTrim) {
        if (tag == null) return null;
        int id = tag.getFiducialId();
        Pose3D cameraPose = tag.getTargetPoseCameraSpace();
        if (cameraPose == null || cameraPose.getPosition() == null || cameraPose.getOrientation() == null) return null;
        Position position = cameraPose.getPosition().toUnit(DistanceUnit.METER);
        YawPitchRollAngles angles = cameraPose.getOrientation();
        return projectTag(alliance, id, new Vector(position.x, position.y, position.z),
                angles.getYaw(AngleUnit.RADIANS), angles.getPitch(AngleUnit.RADIANS),
                angles.getRoll(AngleUnit.RADIANS), pose, turretDegrees, regionalTrim);
    }

    static Observation projectTag(Alliance alliance, int id, Vector tag, double yaw, double pitch, double roll,
                                  Pose pose, double turretDegrees) {
        return projectTag(alliance, id, tag, yaw, pitch, roll, pose, turretDegrees, false);
    }

    static Observation projectTag(Alliance alliance, int id, Vector tag, double yaw, double pitch, double roll,
                                  Pose pose, double turretDegrees, boolean regionalTrim) {
        int index = id - alliance.firstTagId;
        if (index < 0 || index >= 8 || !tag.valid() || tag.z <= 0.15 || tag.z > 4.5) return null;
        Vector down = new Vector(0, 1, 0).rotate(yaw, pitch, roll);
        Vector inward = new Vector(0, 0, 1).rotate(yaw, pitch, roll);
        double downUp = cameraToTurret(down).z;
        double inwardUp = cameraToTurret(inward).z;
        if (!(Math.abs(downUp) >= Math.sin(Math.toRadians(25))
                && Math.abs(downUp) <= Math.sin(Math.toRadians(35))
                && inwardUp >= 0.60 && inward.dot(tag) > 0)) return null;

        boolean tagCellUp = downUp > 0;
        boolean tagOnAudienceCell = id >= alliance.firstAudienceTagId && id < alliance.firstAudienceTagId + 4;
        boolean audience = tagOnAudienceCell == tagCellUp;
        double alongDown = tagCellUp ? UP_TAG_TO_OPENING_Y : DOWN_TAG_TO_OPENING_Y;
        double up = tagCellUp ? UP_TAG_TO_OPENING_Z : DOWN_TAG_TO_OPENING_Z;
        double turretAngle = Math.toRadians(turretDegrees);
        Vector pivotToTag = LENS_FROM_PIVOT.plus(cameraToTurret(tag));
        // The tag's printed right edge supplies the HIVE heading. Use the nominal stable tilt for the offset.
        Vector right = cameraToTurret(new Vector(1, 0, 0).rotate(yaw, pitch, roll));
        double horizontalLength = Math.hypot(right.x, right.y);
        if (horizontalLength < 0.8) return null;
        double rx = right.x / horizontalLength;
        double ry = right.y / horizontalLength;
        double alongRight = -AUDIENCE_TAG_TO_OPENING_X[index % 4];
        // Horizontal printed-down is 90 degrees CCW from printed-right in the turret frame.
        Vector offset = new Vector(rx * alongRight - ry * alongDown, ry * alongRight + rx * alongDown, up);
        Vector pivotToOpening = pivotToTag.plus(offset);
        double error = Math.toDegrees(Math.atan2(pivotToOpening.y, pivotToOpening.x));
        if (!pivotToOpening.valid() || Math.abs(pivotToOpening.z + PIVOT.z - OPENING_HEIGHT) > 0.40
                || Math.abs(error) > 55) return null;
        if (regionalTrim) {
            // Project the approach onto printed-right using the untrimmed opening and the turret pivot.
            double range = Math.hypot(pivotToOpening.x, pivotToOpening.y);
            double side = range > 0 ? -(pivotToOpening.x * rx + pivotToOpening.y * ry) / range : 0;
            double rightTrim = (tagCellUp ? UP_TAG_SIDE_RIGHT_TRIM_INCHES : DOWN_TAG_SIDE_RIGHT_TRIM_INCHES) * side;
            double downTrim = tagCellUp ? UP_TAG_DOWN_TRIM_INCHES + TAG_SIDE_DOWN_TRIM_INCHES * Math.abs(side)
                    : DOWN_TAG_DOWN_TRIM_INCHES - TAG_SIDE_DOWN_TRIM_INCHES * Math.abs(side);
            pivotToOpening = pivotToOpening.plus(new Vector(
                    DistanceUnit.METER.fromInches(rx * rightTrim - ry * downTrim),
                    DistanceUnit.METER.fromInches(ry * rightTrim + rx * downTrim), 0));
            error = Math.toDegrees(Math.atan2(pivotToOpening.y, pivotToOpening.x));
        }
        Vector chassisRelative = pivotToOpening.rotate(turretAngle, 0, 0);
        // Pinpoint can carry the camera target through a dropout. Its field map never vetoes live vision.
        Vector aim = pose == null ? chassisRelative : pose.toField(PIVOT.plus(chassisRelative));
        return new Observation(id, audience, aim, tag.dot(tag), error);
    }

    private static Vector cameraToTurret(Vector camera) {
        return new Vector(camera.z, -camera.x, -camera.y).rotate(CAMERA_YAW, -CAMERA_PITCH_UP, 0);
    }

    public double getMappedOpeningDistanceInches(double robotXInches, double robotYInches) {
        return mappedOpeningDistanceInches(alliance, robotXInches, robotYInches, Boolean.TRUE.equals(tracker.row));
    }

    public Boolean getSelectedAudienceCell() {
        return tracker.row;
    }

    /** Compare the ramped command with the active goal. The servo has no position feedback. */
    public boolean isAimCommandReady(double toleranceDegrees) {
        return tracker.source != Source.HOLD && tracker.aim != null && !tracker.wrapping && !tracker.atLimit
                && Math.abs(tracker.command - tracker.goal) <= toleranceDegrees;
    }

    public void toggleMappedOpening() {
        tracker.toggleMappedOpening();
    }

    /** Select a CELL once map tracking is active. Returns false while vision owns aim or during a wrap. */
    public boolean selectMappedOpening(boolean audience) {
        return tracker.selectMappedOpening(audience);
    }

    static double mappedOpeningDistanceInches(Alliance alliance, double robotXInches, double robotYInches,
                                              boolean audience) {
        return Math.hypot(alliance.hiveXInches - robotXInches, openingYInches(audience) - robotYInches);
    }

    public void addTelemetry(Telemetry telemetry) {
        boolean cameraOnly = cameraRelative;
        telemetry.addData("POLLEN target", "%s / %s / %s", alliance, TRACKING_MODE, tracker.source);
        telemetry.addData("Aim command", "%.1f / %.1f deg%s", tracker.command, tracker.goal,
                tracker.source == Source.HOLD ? "" : tracker.wrapping ? " (wrapping)"
                        : tracker.atLimit ? " (travel limit)" : "");
        double servoPosition = SERVO_CALIBRATION.commandPositionForAngle(tracker.command);
        telemetry.addData("Servo command", "%.3f (%d us)", servoPosition,
                SERVO_CALIBRATION.commandedPulseMicros(servoPosition));
        telemetry.addData("HIVE opening", "%s / %s", tracker.row == null ? "Unknown"
                : tracker.row ? "Audience" : "Opposite", tracker.openingSource);
        if (tracker.aim != null && tracker.source != Source.HOLD) {
            telemetry.addData(cameraOnly ? "Opening from pivot forward / left (in)" : "Opening aim X / Y (in)", "%.1f / %.1f",
                    DistanceUnit.METER.toInches(tracker.aim.x), DistanceUnit.METER.toInches(tracker.aim.y));
            telemetry.addData(cameraOnly ? "Chassis aim command / target" : "Field aim command / target", "%.1f / %.1f deg",
                    Math.IEEEremainder(tracker.headingDegrees + tracker.command, 360), tracker.fieldBearing);
        }
        telemetry.addData("Limelight", "%s | %d tags | %.0f ms", frameStatus, rawTags, captureAge);
        if (tracker.accepted != null) {
            double ageMs = (System.nanoTime() * 1e-9 - tracker.acceptedAt) * 1000;
            telemetry.addData("Accepted tag", "%d | %.0f ms ago", tracker.accepted.id, ageMs);
            telemetry.addData("Vision aim error", "%+.1f deg", tracker.accepted.error);
            if (!cameraOnly) {
                Vector map = alliance.mapOpening(tracker.accepted.audience);
                telemetry.addData("Vision vs map X / Y (in)", "%+.1f / %+.1f",
                        DistanceUnit.METER.toInches(tracker.accepted.point.x - map.x),
                        DistanceUnit.METER.toInches(tracker.accepted.point.y - map.y));
            }
        }
        if (tracker.source == Source.HOLD) {
            if (tracker.nearOpening) telemetry.addLine("Too close to the HIVE opening");
            else if (tracker.nearHinge) telemetry.addLine("Near HIVE hinge and field centerline");
        }
    }

    private void logTracking(double now, Pose pose) {
        if (now < nextDiagnosticTime && tracker.source == loggedSource) return;
        nextDiagnosticTime = now + 0.20;
        loggedSource = tracker.source;
        Vector aim = tracker.aim;
        Observation accepted = tracker.accepted;
        Vector map = accepted == null || cameraRelative ? null : alliance.mapOpening(accepted.audience);
        double servoPosition = SERVO_CALIBRATION.commandPositionForAngle(tracker.command);
        RobotLog.ii("PollenTracking", "%.3fs mode=%s source=%s cell=%s poseIn=(%.2f,%.2f) headingDeg=%.2f headingRateDegS=%.2f "
                        + "servo=%.4f pulseUs=%d commandDeg=%.2f goalDeg=%.2f bearingDeg=%.2f wrap=%b limit=%b aimIn=(%.2f,%.2f) "
                        + "frame=%s tags=%d captureMs=%.1f acceptedId=%d acceptedAgeMs=%.1f residualIn=(%.2f,%.2f)",
                now - homeStarted, TRACKING_MODE, tracker.source, tracker.row == null ? "unknown" : tracker.row ? "audience" : "opposite",
                pose == null ? Double.NaN : DistanceUnit.METER.toInches(pose.x),
                pose == null ? Double.NaN : DistanceUnit.METER.toInches(pose.y),
                pose == null ? Double.NaN : Math.toDegrees(pose.heading),
                pose == null ? Double.NaN : pose.headingRateDegrees,
                servoPosition, SERVO_CALIBRATION.commandedPulseMicros(servoPosition), tracker.command, tracker.goal,
                tracker.source == Source.HOLD ? Double.NaN : tracker.fieldBearing,
                tracker.wrapping, tracker.atLimit,
                aim == null ? Double.NaN : DistanceUnit.METER.toInches(aim.x),
                aim == null ? Double.NaN : DistanceUnit.METER.toInches(aim.y),
                frameStatus, rawTags, captureAge, accepted == null ? -1 : accepted.id,
                accepted == null ? Double.NaN : 1000 * (now - tracker.acceptedAt),
                map == null ? Double.NaN : DistanceUnit.METER.toInches(accepted.point.x - map.x),
                map == null ? Double.NaN : DistanceUnit.METER.toInches(accepted.point.y - map.y));
    }

    public void stop() {
        if (camera != null) camera.stop();
    }

    private static double openingYInches(boolean audience) {
        return audience ? BLUE_AUDIENCE_Y_INCHES : BLUE_OPPOSITE_Y_INCHES;
    }

    static Vector turretPivotOffset(double leftMm, double backMm) {
        // Robot coordinates are forward, left, up in meters.
        return new Vector(-backMm / 1000.0, leftMm / 1000.0, TURRET_PIVOT_HEIGHT_METERS);
    }

    static final class Tracker {
        private final Alliance alliance;
        private final ArrayDeque<Sample> history = new ArrayDeque<>();
        private final ArrayDeque<ServoSample> servoHistory = new ArrayDeque<>();
        Boolean row;
        private Boolean lastFieldAudience;
        private OpeningSource openingSource = OpeningSource.FIELD_HALF;
        Observation accepted;
        private double acceptedAt = Double.NEGATIVE_INFINITY;
        private double lastObservation = Double.NEGATIVE_INFINITY;
        private double lastStep = Double.NaN;
        private double lastValidPoseAt = Double.NEGATIVE_INFINITY;
        private Vector aim;
        private Vector visionOpening;
        private double continuousGoal = Double.NaN;
        private boolean wrapping;
        private double wrapSettledAt = Double.NEGATIVE_INFINITY;
        private double headingDegrees;
        private double fieldBearing;
        private double lastRotationHeading = Double.NaN;
        private double lastTurnMotionAt = Double.NEGATIVE_INFINITY;
        private double turnDirection;
        private double turnTravel;
        private double steadyMapGoal = Double.NaN;
        private double steadyMapTime;
        private double previousMapGoalChange;
        private int mapMotionSamples;
        double command;
        double goal;
        private double speed;
        boolean nearHinge;
        private boolean nearOpening;
        boolean atLimit;
        Source source = Source.HOLD;

        Tracker(Alliance alliance) {
            this.alliance = alliance;
        }

        void clearTarget() {
            row = null;
            lastFieldAudience = null;
            openingSource = OpeningSource.FIELD_HALF;
            accepted = null;
            acceptedAt = Double.NEGATIVE_INFINITY;
            aim = null;
            visionOpening = null;
            nearHinge = false;
            nearOpening = false;
            clearBearingRoute();
            wrapSettledAt = Double.NEGATIVE_INFINITY;
        }

        private void discardVisionTarget() {
            if (accepted == null) return;
            accepted = null;
            acceptedAt = Double.NEGATIVE_INFINITY;
            visionOpening = null;
            aim = null;
        }

        void changeAimReference() {
            discardVisionTarget();
            aim = null;
            nearOpening = false;
            clearBearingRoute();
            clearRotationLead();
        }

        void clearPose() {
            clearTarget();
            clearHistory();
            clearRotationLead();
            lastObservation = Double.NEGATIVE_INFINITY;
            lastValidPoseAt = Double.NEGATIVE_INFINITY;
        }

        void clearHistory() {
            history.clear();
            servoHistory.clear();
        }

        void record(double now, Pose pose) {
            if (!history.isEmpty() && now <= history.peekLast().time) return;
            history.addLast(new Sample(now, pose));
            while (now - history.peekFirst().time > 0.40) history.removeFirst();
        }

        void recordServo(double now, double angle) {
            // The Hub holds the last whole-microsecond command until the next write.
            if (servoHistory.isEmpty() || angle != servoHistory.peekLast().angle) {
                servoHistory.addLast(new ServoSample(now, angle));
            }
            double keepAfter = now - 0.40;
            while (servoHistory.size() > 1) {
                ServoSample first = servoHistory.removeFirst();
                if (servoHistory.peekFirst().time > keepAfter) {
                    servoHistory.addFirst(first);
                    break;
                }
            }
        }

        double servoAngleForExposure(double capture) {
            return servoAngleAt(capture - SERVO_RESPONSE, SERVO_EXPOSURE_HALF_WINDOW);
        }

        double servoAngleAt(double time, double halfWindow) {
            double start = time - halfWindow;
            double end = time + halfWindow;
            double angleTime = 0;
            Iterator<ServoSample> newestFirst = servoHistory.descendingIterator();
            while (newestFirst.hasNext()) {
                ServoSample sample = newestFirst.next();
                if (sample.time > end) continue;
                if (halfWindow == 0) return sample.angle;
                angleTime += (end - Math.max(start, sample.time)) * sample.angle;
                if (sample.time <= start) return angleTime / (2 * halfWindow);
                end = sample.time;
            }
            return Double.NaN;
        }

        Sample sampleAt(double time) {
            Sample before = null;
            for (Sample after : history) {
                if (after.time == time) return after;
                if (after.time > time) {
                    if (before == null) return null;
                    if (after.time - before.time > 0.10) return null;
                    double t = (time - before.time) / (after.time - before.time);
                    Pose a = before.pose;
                    Pose b = after.pose;
                    if (a == null || b == null) return new Sample(time, null);
                    double heading = a.heading + t * Math.IEEEremainder(b.heading - a.heading, 2 * Math.PI);
                    return new Sample(time, new Pose(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), heading));
                }
                before = after;
            }
            return before != null && time - before.time <= 0.005 ? before : null;
        }

        boolean observe(Observation observation, double capture) {
            if (capture <= lastObservation) return false;
            lastObservation = capture;
            // A fast sweep makes the turret angle inferred from the servo command unreliable.
            if (wrapping || capture <= wrapSettledAt) return false;
            accepted = observation;
            visionOpening = observation.point;
            acceptedAt = capture;
            openingSource = OpeningSource.LIMELIGHT;
            selectOpening(observation.audience);
            return true;
        }

        void toggleMappedOpening() {
            if (row != null) selectMappedOpening(!row);
        }

        boolean selectMappedOpening(boolean audience) {
            if (source != Source.PINPOINT_MAP || wrapping) return false;
            openingSource = OpeningSource.DRIVER;
            selectOpening(audience);
            return true;
        }

        private void selectOpening(boolean audience) {
            // Blend source corrections within one CELL. A CELL change immediately selects its own aim point.
            if (row == null || row != audience) {
                aim = null;
                nearOpening = false;
                clearBearingRoute();
            }
            row = audience;
        }

        private void clearBearingRoute() {
            continuousGoal = Double.NaN;
            steadyMapGoal = Double.NaN;
            previousMapGoalChange = 0;
            mapMotionSamples = 0;
            if (wrapping) wrapSettledAt = lastStep;
            wrapping = false;
        }

        private double beginStep(double now) {
            double dt = Double.isNaN(lastStep) ? 0 : clamp(now - lastStep, 0, 0.05);
            lastStep = now;
            return dt;
        }

        void stepCameraOnly(double now) {
            double dt = beginStep(now);
            boolean fresh = now - acceptedAt <= VISION_LOSS_SECONDS;
            if (visionOpening == null || (!fresh && !wrapping)) {
                visionOpening = null;
                aim = null;
                hold();
                return;
            }
            // The last chassis-relative bearing can finish an active wrap. It cannot follow chassis motion.
            source = fresh ? Source.LIMELIGHT : Source.LIMELIGHT_LAST_TAG;
            stepTowards(now, dt, CAMERA_AIM_PIVOT, visionOpening, null, 0, 0);
        }

        void stepPinpointOnly(double now, Pose pose) {
            discardVisionTarget();
            step(now, pose, true);
        }

        void step(double now, Pose pose) {
            step(now, pose, false);
        }

        private void step(double now, Pose pose, boolean mapOnly) {
            double dt = beginStep(now);
            if (pose == null) {
                clearRotationLead();
                nearHinge = false;
                nearOpening = false;
                if (wrapping && now - lastValidPoseAt <= WRAP_POSE_GAP_SECONDS) {
                    holdCommand();
                } else {
                    hold();
                }
                return;
            }
            if (source == Source.HOLD && wrapping && now - lastValidPoseAt > WRAP_POSE_GAP_SECONDS) {
                clearBearingRoute();
            }
            lastValidPoseAt = now;
            double heading = Math.toDegrees(pose.heading);
            double turnRate = confirmedTurnRate(now, heading, pose.headingRateDegrees);
            double age = now - acceptedAt;
            updateFieldHalf(pose, mapOnly);
            Vector pivot = pose.toField(PIVOT);
            Vector hinge = new Vector(DistanceUnit.METER.fromInches(alliance.hiveXInches), CENTER, 0);
            nearHinge = hinge.distance(pivot) < (nearHinge ? 0.60 : 0.45);
            // Only veto map aim from hinge proximity when the robot is in the ambiguous center strip.
            if (nearHinge && Math.abs(pose.y - CENTER) <= FIELD_HALF_DEADBAND_METERS
                    && age > VISION_LOSS_SECONDS) {
                hold();
                return;
            }
            Vector target;
            Vector openingForHold = null;
            source = Source.PINPOINT_MAP;
            // Keep the same corrected field point for the sweep while recomputing its bearing.
            if (visionOpening != null && (age <= REMEMBER_SECONDS || wrapping)) {
                target = visionOpening;
                source = age <= VISION_LOSS_SECONDS ? Source.LIMELIGHT : Source.PINPOINT_LAST_TAG;
            } else {
                visionOpening = null;
                target = alliance.mapAim(row, pivot);
                openingForHold = alliance.mapOpening(row);
            }
            stepTowards(now, dt, pivot, target, openingForHold, heading, turnRate);
        }

        private void updateFieldHalf(Pose pose, boolean mapOnly) {
            // Seed the first CELL from the pose even inside the deadband. Keep that CELL through jitter.
            if (row != null && Math.abs(pose.y - CENTER) <= FIELD_HALF_DEADBAND_METERS) return;
            boolean audience = pose.y < CENTER;
            // Keep a camera-selected CELL through in-zone dropout and same-half exits.
            // On a map-only crossing, reselect after any committed sweep finishes.
            if (openingSource == OpeningSource.LIMELIGHT && lastFieldAudience != null && lastFieldAudience != audience) {
                if (!mapOnly || wrapping) return;
                openingSource = OpeningSource.FIELD_HALF;
            }
            lastFieldAudience = audience;
            if (openingSource == OpeningSource.FIELD_HALF) selectOpening(audience);
        }

        private void clearRotationLead() {
            lastRotationHeading = Double.NaN;
            lastTurnMotionAt = Double.NEGATIVE_INFINITY;
            turnDirection = 0;
            turnTravel = 0;
        }

        private double confirmedTurnRate(double now, double heading, double rate) {
            double delta = Double.isNaN(lastRotationHeading) ? 0 : Math.IEEEremainder(heading - lastRotationHeading, 360);
            lastRotationHeading = heading;
            double direction = Double.isFinite(rate) && Math.abs(rate) > ROTATION_RATE_DEADBAND_DEGREES_PER_SECOND
                    ? Math.signum(rate) : 0;
            if (direction != turnDirection) {
                turnDirection = direction;
                turnTravel = 0;
                lastTurnMotionAt = Double.NEGATIVE_INFINITY;
                return 0;
            }
            if (direction == 0) return 0;
            // Small alternating gyro motion cannot build the same-direction travel needed for lead.
            double progress = direction * delta;
            if (progress > 0) lastTurnMotionAt = now;
            if (now - lastTurnMotionAt > ROTATION_LEAD_STALE_SECONDS) {
                turnTravel = 0;
                return 0;
            }
            turnTravel = clamp(turnTravel + progress, 0, ROTATION_LEAD_FULL_DEGREES);
            double weight = clamp((turnTravel - ROTATION_LEAD_START_DEGREES)
                    / (ROTATION_LEAD_FULL_DEGREES - ROTATION_LEAD_START_DEGREES), 0, 1);
            return rate * weight;
        }

        private void stepTowards(double now, double dt, Vector pivot, Vector target, Vector openingForHold,
                                 double headingDegrees, double headingRateDegrees) {
            aim = aim == null || source == Source.LIMELIGHT ? target
                    : aim.mix(target, 1 - Math.exp(-dt / 0.12));
            double openingHoldDistance = nearOpening ? 0.35 : 0.30;
            nearOpening = openingForHold == null
                    ? pivot.distance(aim) < openingHoldDistance || pivot.distance(target) < openingHoldDistance
                    : pivot.distance(openingForHold) < openingHoldDistance;
            if (nearOpening) {
                hold();
                return;
            }
            fieldBearing = Math.toDegrees(Math.atan2(aim.y - pivot.y, aim.x - pivot.x));
            this.headingDegrees = headingDegrees;
            double bearing = fieldBearing - headingDegrees;
            if (Double.isNaN(continuousGoal)) {
                // The travel exceeds 360 degrees, so either equivalent bearing can be reachable.
                continuousGoal = command + Math.IEEEremainder(bearing - command, 360);
                if (Math.abs(continuousGoal) > TRAVEL_DEGREES + TRAVEL_ROUNDING_TOLERANCE_DEGREES) {
                    continuousGoal -= Math.copySign(360, continuousGoal);
                }
                wrapping = Math.abs(continuousGoal - command) > 180;
            } else {
                continuousGoal += Math.IEEEremainder(bearing - continuousGoal, 360);
            }
            // Switch branches on the first out-of-range update and keep that branch through the sweep.
            if (!wrapping && Math.abs(continuousGoal) > TRAVEL_DEGREES + TRAVEL_ROUNDING_TOLERANCE_DEGREES) {
                continuousGoal -= Math.copySign(360, continuousGoal);
                wrapping = true;
            }
            atLimit = Math.abs(continuousGoal) >= TRAVEL_DEGREES - TRAVEL_ROUNDING_TOLERANCE_DEGREES;
            // Select and commit the wrap from the current bearing. The lead only adjusts the servo goal within that route.
            double lead = wrapping || atLimit ? 0 : rotationLead(pivot, headingDegrees, headingRateDegrees);
            double previousGoal = goal;
            goal = atLimit ? Math.copySign(TRAVEL_DEGREES, continuousGoal)
                    : clamp(continuousGoal + lead, -TRAVEL_DEGREES, TRAVEL_DEGREES);
            double error = goal - command;
            double deadband = Math.abs(goal) == TRAVEL_DEGREES ? 0
                    : wrapping ? 0.15 : SETTLED_AIM_DEADBAND_DEGREES;
            boolean mapTracking = source == Source.PINPOINT_MAP && !wrapping && !atLimit;
            boolean movingMapAim = updateMapMotion(mapTracking, goal - previousGoal);
            if (mapTracking && Math.abs(error) <= deadband) {
                // A steady bearing can finish the last part of the move without following pose jitter.
                if (Double.isNaN(steadyMapGoal) || Math.abs(goal - steadyMapGoal) > STEADY_MAP_AIM_DEADBAND_DEGREES) {
                    steadyMapGoal = goal;
                    steadyMapTime = 0;
                } else if (steadyMapTime < STEADY_MAP_AIM_SECONDS) {
                    steadyMapTime += dt;
                }
                if (movingMapAim || steadyMapTime >= STEADY_MAP_AIM_SECONDS) {
                    deadband = STEADY_MAP_AIM_DEADBAND_DEGREES;
                }
            } else {
                steadyMapGoal = Double.NaN;
            }
            if (Math.abs(error) <= deadband && Math.abs(speed) < 3) {
                speed = 0;
                if (wrapping) {
                    wrapping = false;
                    wrapSettledAt = now;
                }
                return;
            }
            // Near map aim, do not carry a small ramp velocity away from a goal that just reversed.
            if (source == Source.PINPOINT_MAP && !wrapping && Math.abs(error) <= MAP_REVERSAL_ERROR_DEGREES
                    && Math.abs(speed) <= MAP_REVERSAL_SPEED_DEGREES_PER_SECOND && speed * error < 0) {
                speed = 0;
            }
            double acceleration = SHAFT_ACCEL * SERVO_CALIBRATION.gearRatio;
            double desiredSpeed = Math.copySign(Math.min(SHAFT_SPEED * SERVO_CALIBRATION.gearRatio,
                    Math.sqrt(2 * acceleration * Math.abs(error))), error);
            double nextSpeed = speed + clamp(desiredSpeed - speed, -acceleration * dt, acceleration * dt);
            double delta = (speed + nextSpeed) * 0.5 * dt;
            if (delta * error >= 0 && Math.abs(delta) >= Math.abs(error)) {
                command = goal;
                speed = 0;
            } else {
                command = clamp(command + delta, -TRAVEL_DEGREES, TRAVEL_DEGREES);
                speed = Math.abs(command) == TRAVEL_DEGREES && command * nextSpeed > 0 ? 0 : nextSpeed;
            }
        }

        private boolean updateMapMotion(boolean mapTracking, double change) {
            if (!mapTracking) {
                previousMapGoalChange = 0;
                mapMotionSamples = 0;
                return false;
            }
            // Average adjacent changes before checking direction, to suppress alternating sample jitter.
            double averageChange = (previousMapGoalChange + change) * 0.5;
            previousMapGoalChange = change;
            if (Math.abs(averageChange) < MAP_MOTION_SAMPLE_DEGREES) {
                mapMotionSamples = 0;
            } else {
                int direction = averageChange > 0 ? 1 : -1;
                int samples = mapMotionSamples * direction > 0 ? Math.abs(mapMotionSamples) + 1 : 1;
                mapMotionSamples = direction * Math.min(samples, MAP_MOTION_CONFIRM_SAMPLES);
            }
            return Math.abs(mapMotionSamples) == MAP_MOTION_CONFIRM_SAMPLES;
        }

        private double rotationLead(Vector pivot, double heading, double rate) {
            if (rate == 0) return 0;
            double headingChange = clamp(rate * ROTATION_LEAD_SECONDS,
                    -MAX_ROTATION_LEAD_DEGREES, MAX_ROTATION_LEAD_DEGREES);
            Vector offset = PIVOT.rotate(Math.toRadians(heading), 0, 0);
            Vector predictedOffset = PIVOT.rotate(Math.toRadians(heading + headingChange), 0, 0);
            double futureBearing = Math.toDegrees(Math.atan2(aim.y - pivot.y - predictedOffset.y + offset.y,
                    aim.x - pivot.x - predictedOffset.x + offset.x));
            double lead = Math.IEEEremainder(futureBearing - fieldBearing - headingChange, 360);
            return clamp(lead, -MAX_ROTATION_LEAD_DEGREES, MAX_ROTATION_LEAD_DEGREES);
        }

        private void hold() {
            clearBearingRoute();
            holdCommand();
        }

        private void holdCommand() {
            source = Source.HOLD;
            speed = 0;
            atLimit = false;
            goal = command;
        }
    }

    static final class Observation {
        final int id;
        final boolean audience;
        final Vector point;
        final double rangeSquared;
        final double error;

        Observation(int id, boolean audience, Vector point, double rangeSquared, double error) {
            this.id = id;
            this.audience = audience;
            this.point = point;
            this.rangeSquared = rangeSquared;
            this.error = error;
        }

        boolean closerThan(Observation other) {
            return other == null || rangeSquared < other.rangeSquared
                    || (rangeSquared == other.rangeSquared && id < other.id);
        }
    }

    static final class Pose {
        final double x, y, heading;
        final double headingRateDegrees;

        Pose(double x, double y, double heading) {
            this(x, y, heading, 0);
        }

        Pose(double x, double y, double heading, double headingRateDegrees) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.headingRateDegrees = headingRateDegrees;
        }

        boolean valid() {
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
        }

        Vector toField(Vector local) {
            return new Vector(x, y, 0).plus(local.rotate(heading, 0, 0));
        }
    }

    static final class Sample {
        final double time;
        final Pose pose;

        Sample(double time, Pose pose) {
            this.time = time;
            this.pose = pose;
        }
    }

    private static final class ServoSample {
        final double time;
        final double angle;

        ServoSample(double time, double angle) {
            this.time = time;
            this.angle = angle;
        }
    }

    static final class Vector {
        final double x, y, z;

        Vector(double x, double y, double z) {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        boolean valid() {
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z);
        }

        Vector plus(Vector other) {
            return new Vector(x + other.x, y + other.y, z + other.z);
        }

        double dot(Vector other) {
            return x * other.x + y * other.y + z * other.z;
        }

        double distance(Vector other) {
            return Math.hypot(x - other.x, y - other.y);
        }

        Vector mix(Vector other, double weight) {
            return new Vector(x + (other.x - x) * weight, y + (other.y - y) * weight,
                    z + (other.z - z) * weight);
        }

        Vector rotate(double yaw, double pitch, double roll) {
            double cr = Math.cos(roll), sr = Math.sin(roll);
            double cp = Math.cos(pitch), sp = Math.sin(pitch);
            double cy = Math.cos(yaw), sy = Math.sin(yaw);
            double rotatedY = cr * y - sr * z;
            double rolledZ = sr * y + cr * z;
            double rotatedX = cp * x + sp * rolledZ;
            return new Vector(cy * rotatedX - sy * rotatedY, sy * rotatedX + cy * rotatedY,
                    -sp * x + cp * rolledZ);
        }
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
