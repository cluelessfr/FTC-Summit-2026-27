package org.firstinspires.ftc.teamcode.turret;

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

import java.util.ArrayDeque;
import java.util.List;
import java.util.Objects;

/** Tracks the raised HIVE opening for the selected alliance. */
public final class PollenTurret {
    private static final TrackingMode TRACKING_MODE = TrackingMode.COMBINED;
    private enum TrackingMode { PINPOINT_ONLY, LIMELIGHT_ONLY, COMBINED }
    private static final int PIPELINE = 0;
    private static final TurretServo.Calibration SERVO_CALIBRATION = TurretServo.POLLEN;
    static final double TRAVEL_DEGREES = SERVO_CALIBRATION.angleForPosition(0.0);
    private static final double TRAVEL_ROUNDING_TOLERANCE_DEGREES = 1e-8;
    private static final double SETTLED_AIM_DEADBAND_DEGREES = 0.30;
    // Keep the loaded command profile below the 25-3's 4.8 V no-load rating of about 545 degrees/s.
    private static final double SHAFT_SPEED = 360.0;
    private static final double SHAFT_ACCEL = 1800.0;
    private static final double SERVO_RESPONSE = 0.030;
    private static final double HOME_SETTLE_SECONDS = 0.65;
    private static final double CAMERA_PITCH_UP = Math.toRadians(77.5);
    private static final double CAMERA_YAW = 0;
    private static final Vector LENS_FROM_PIVOT = new Vector(-0.035, 0, 0.100);
    // Estimate from the photo-test geometry, translated to the current Pinpoint reference.
    static final double TURRET_LEFT_OFFSET_MM = -31.96; // Negative means right.
    static final double TURRET_BACK_OFFSET_MM = 78.42; // Negative means forward.
    private static final Vector PIVOT = turretPivotOffset(TURRET_LEFT_OFFSET_MM, TURRET_BACK_OFFSET_MM);
    private static final Vector CAMERA_AIM_PIVOT = new Vector(0, 0, 0);
    private static final double CENTER = DistanceUnit.METER.fromInches(InitializePinpoint.FIELD_CENTER_INCHES);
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
    private static final double UP_TAG_DOWN_TRIM_INCHES = 0.50;
    private static final double DOWN_TAG_DOWN_TRIM_INCHES = -1.00;
    private static final double TAG_SIDE_DOWN_TRIM_INCHES = 1.50;
    private static final double DOWN_TAG_SIDE_RIGHT_TRIM_INCHES = 0.50;
    private static final double VISION_LOSS_SECONDS = 0.45;
    private static final double REMEMBER_SECONDS = 0.85;

    enum Source { HOLD, LIMELIGHT, LIMELIGHT_LAST_TAG, PINPOINT_LAST_TAG, PINPOINT_MAP }
    private enum OpeningSource { FIELD_HALF, DRIVER, LIMELIGHT }

    public enum Alliance {
        BLUE(BLUE_HIVE_X_INCHES, 38, 38),
        RED(2 * InitializePinpoint.FIELD_CENTER_INCHES - BLUE_HIVE_X_INCHES, 30, 34);

        private final double hiveXInches;
        private final int firstTagId;
        private final int firstAudienceTagId;

        Alliance(double hiveXInches, int firstTagId, int firstAudienceTagId) {
            this.hiveXInches = hiveXInches;
            this.firstTagId = firstTagId;
            this.firstAudienceTagId = firstAudienceTagId;
        }

        Vector mapOpening(boolean audience) {
            return new Vector(DistanceUnit.METER.fromInches(hiveXInches),
                    DistanceUnit.METER.fromInches(openingYInches(audience)), OPENING_HEIGHT);
        }

        Vector mapAim(boolean audience, Vector pivot) {
            Vector opening = mapOpening(audience);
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
        this.pinpoint = pinpoint;
        this.alliance = Objects.requireNonNull(alliance, "alliance");
        tracker = new Tracker(alliance);
        servo = new TurretServo(hardwareMap, SERVO_CALIBRATION);
        homeStarted = System.nanoTime() * 1e-9;
        camera = TRACKING_MODE == TrackingMode.PINPOINT_ONLY ? null : hardwareMap.tryGet(Limelight3A.class, "limelight");
    }

    public void start() {
        frameId = pinpoint.getPoseFrameId();
        if (camera != null) {
            camera.pipelineSwitch(PIPELINE);
            camera.start();
        }
    }

    /** The OpMode updates Pinpoint once before calling this method. */
    public void update() {
        double now = System.nanoTime() * 1e-9;
        Pose current = readPinpointPose();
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
        tracker.record(now, current);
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
        servo.setAngleDegrees(tracker.command);
        logTracking(now, current);
    }

    private Pose readPinpointPose() {
        if (frameId != pinpoint.getPoseFrameId()) {
            frameId = pinpoint.getPoseFrameId();
            visionZoneEnteredAt = Double.POSITIVE_INFINITY;
            tracker.clearPose();
        }
        Pose2D pose = pinpoint.getPose();
        return pose == null ? null : new Pose(pose.getX(DistanceUnit.METER),
                pose.getY(DistanceUnit.METER), pose.getHeading(AngleUnit.RADIANS));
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
        double capture = now - captureAge / 1000.0;
        Sample atCapture = tracker.sampleAt(capture);
        Sample servoSample = tracker.sampleAt(capture - SERVO_RESPONSE);
        if (atCapture == null || servoSample == null || servoSample.time < homeStarted + HOME_SETTLE_SECONDS
                || capture < visionZoneEnteredAt) {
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
                        servoSample.command, exposureInZone);
                if (candidate != null && candidate.closerThan(best)) best = candidate;
            }
        }
        if (best == null) {
            frameStatus = "No usable HIVE tags";
            return;
        }
        frameStatus = tracker.observe(best, capture) ? "Accepted"
                : tracker.wrapping ? "Sweep: keeping last target" : "Exposure already used or from sweep";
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
            double rightTrim = tagCellUp ? 0 : DOWN_TAG_SIDE_RIGHT_TRIM_INCHES * side;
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

    public void toggleMappedOpening() {
        tracker.toggleMappedOpening();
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
        telemetry.addData("Servo command", "%.3f", SERVO_CALIBRATION.positionForAngle(tracker.command));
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
        if (tracker.nearHinge && tracker.source == Source.HOLD) telemetry.addLine("Near HIVE hinge - holding");
    }

    private void logTracking(double now, Pose pose) {
        if (now < nextDiagnosticTime && tracker.source == loggedSource) return;
        nextDiagnosticTime = now + 0.20;
        loggedSource = tracker.source;
        Vector aim = tracker.aim;
        Observation accepted = tracker.accepted;
        Vector map = accepted == null || cameraRelative ? null : alliance.mapOpening(accepted.audience);
        RobotLog.ii("PollenTracking", "%.3fs mode=%s source=%s cell=%s poseIn=(%.2f,%.2f) headingDeg=%.2f "
                        + "servo=%.4f commandDeg=%.2f goalDeg=%.2f wrap=%b limit=%b aimIn=(%.2f,%.2f) "
                        + "frame=%s tags=%d captureMs=%.1f acceptedId=%d acceptedAgeMs=%.1f residualIn=(%.2f,%.2f)",
                now - homeStarted, TRACKING_MODE, tracker.source, tracker.row == null ? "unknown" : tracker.row ? "audience" : "opposite",
                pose == null ? Double.NaN : DistanceUnit.METER.toInches(pose.x),
                pose == null ? Double.NaN : DistanceUnit.METER.toInches(pose.y),
                pose == null ? Double.NaN : Math.toDegrees(pose.heading),
                SERVO_CALIBRATION.positionForAngle(tracker.command), tracker.command, tracker.goal,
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
        return new Vector(-backMm / 1000.0, leftMm / 1000.0, 0.21873);
    }

    static final class Tracker {
        private final Alliance alliance;
        private final ArrayDeque<Sample> history = new ArrayDeque<>();
        Boolean row;
        private OpeningSource openingSource = OpeningSource.FIELD_HALF;
        Observation accepted;
        private double acceptedAt = Double.NEGATIVE_INFINITY;
        private double lastObservation = Double.NEGATIVE_INFINITY;
        private double lastStep = Double.NaN;
        private Vector aim;
        private Vector visionOpening;
        private double continuousGoal = Double.NaN;
        private boolean wrapping;
        private double wrapSettledAt = Double.NEGATIVE_INFINITY;
        private double headingDegrees;
        private double fieldBearing;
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
        }

        void clearPose() {
            clearTarget();
            clearHistory();
            lastObservation = Double.NEGATIVE_INFINITY;
        }

        void clearHistory() {
            history.clear();
        }

        void record(double now, Pose pose) {
            if (!history.isEmpty() && now - history.peekLast().time < 0.004) return;
            history.addLast(new Sample(now, pose, command));
            while (now - history.peekFirst().time > 0.40) history.removeFirst();
        }

        Sample sampleAt(double time) {
            Sample before = null;
            for (Sample after : history) {
                if (after.time >= time) {
                    if (before == null) return after.time == time ? after : null;
                    if (after.time - before.time > 0.10) return null;
                    double t = (time - before.time) / (after.time - before.time);
                    double commandAtCapture = before.command + t * (after.command - before.command);
                    Pose a = before.pose;
                    Pose b = after.pose;
                    if (a == null || b == null) return new Sample(time, null, commandAtCapture);
                    double heading = a.heading + t * Math.IEEEremainder(b.heading - a.heading, 2 * Math.PI);
                    return new Sample(time, new Pose(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), heading),
                            commandAtCapture);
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
            if (source != Source.PINPOINT_MAP || row == null || wrapping) return;
            openingSource = OpeningSource.DRIVER;
            selectOpening(!row);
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
            stepTowards(now, dt, CAMERA_AIM_PIVOT, visionOpening, null, 0);
        }

        void stepPinpointOnly(double now, Pose pose) {
            discardVisionTarget();
            step(now, pose);
        }

        void step(double now, Pose pose) {
            double dt = beginStep(now);
            if (pose == null) {
                hold();
                return;
            }
            if (openingSource == OpeningSource.FIELD_HALF && Math.abs(pose.y - CENTER) > 0.0508) {
                selectOpening(pose.y < CENTER);
            }
            Vector pivot = pose.toField(PIVOT);
            Vector hinge = new Vector(DistanceUnit.METER.fromInches(alliance.hiveXInches), CENTER, 0);
            nearHinge = hinge.distance(pivot) < (nearHinge ? 0.60 : 0.45);
            double age = now - acceptedAt;
            if (row == null || (nearHinge && age > VISION_LOSS_SECONDS)) {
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
            stepTowards(now, dt, pivot, target, openingForHold, Math.toDegrees(pose.heading));
        }

        private void stepTowards(double now, double dt, Vector pivot, Vector target, Vector openingForHold,
                                 double headingDegrees) {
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
            goal = atLimit ? Math.copySign(TRAVEL_DEGREES, continuousGoal) : continuousGoal;
            double error = goal - command;
            double deadband = Math.abs(goal) == TRAVEL_DEGREES ? 0
                    : wrapping ? 0.15 : SETTLED_AIM_DEADBAND_DEGREES;
            if (Math.abs(error) <= deadband && Math.abs(speed) < 3) {
                speed = 0;
                if (wrapping) {
                    wrapping = false;
                    wrapSettledAt = now;
                }
                return;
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

        private void hold() {
            source = Source.HOLD;
            clearBearingRoute();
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

        Pose(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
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
        final double command;

        Sample(double time, Pose pose, double command) {
            this.time = time;
            this.pose = pose;
            this.command = command;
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
