package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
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

/** Tracks the raised blue HIVE opening using the selected aiming source. */
public final class PollenTrackingTurret {
    private static final TrackingMode TRACKING_MODE = TrackingMode.LIMELIGHT_ONLY;
    private enum TrackingMode { PINPOINT_ONLY, LIMELIGHT_ONLY, COMBINED }
    private static final int PIPELINE = 0;
    static final String SERVO_NAME = "pollenTurret";
    static final Servo.Direction SERVO_DIRECTION = Servo.Direction.FORWARD;
    static final double HOME = 0.5;
    // goBILDA 2000-0025-0003 in default positional mode.
    static final PwmRange SERVO_PWM_RANGE = new PwmRange(500, 2500, 20_000);
    private static final double SHAFT_DEGREES_PER_MICROSECOND = 0.15;
    private static final double GEAR_RATIO = 5.4 / 3.5; // Turret output degrees per servo input degree.
    static final double DEGREES_PER_SERVO_UNIT = (SERVO_PWM_RANGE.usPulseUpper - SERVO_PWM_RANGE.usPulseLower)
            * SHAFT_DEGREES_PER_MICROSECOND * GEAR_RATIO;
    static final double TRAVEL_DEGREES = DEGREES_PER_SERVO_UNIT / 2.0;
    private static final double WRAP_MARGIN_DEGREES = 12.0;
    private static final double WRAP_STEADY_MARGIN_DEGREES = 0.25;
    private static final double WRAP_STEADY_SECONDS = 0.30;
    private static final double SETTLED_AIM_DEADBAND_DEGREES = 0.30;
    // Keep the loaded command profile below the 25-3's 4.8 V no-load rating of about 545 degrees/s.
    private static final double SHAFT_SPEED = 360.0;
    private static final double SHAFT_ACCEL = 1800.0;
    private static final double SERVO_RESPONSE = 0.030;
    private static final double HOME_SETTLE_SECONDS = 0.65;
    private static final double CAMERA_PITCH_UP = Math.toRadians(50.0);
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
    static final double BLUE_HIVE_X_INCHES = 84;
    static final double BLUE_AUDIENCE_Y_INCHES = 57.28;
    static final double BLUE_OPPOSITE_Y_INCHES = 86.72;
    // Field CAD offsets from a printed tag center to the raised opening, in meters.
    private static final double[] AUDIENCE_TAG_TO_OPENING_X = {0.165354, 0.070104, -0.069596, -0.164846};
    private static final double UP_TAG_TO_OPENING_Y = 0.040825;
    private static final double DOWN_TAG_TO_OPENING_Y = -0.669019;
    private static final double UP_TAG_TO_OPENING_Z = 0.192307;
    private static final double DOWN_TAG_TO_OPENING_Z = 0.554995;
    private static final double VISION_LOSS_SECONDS = 0.45;
    private static final double REMEMBER_SECONDS = 0.85;

    enum Source { HOLD, LIMELIGHT, LIMELIGHT_LAST_TAG, PINPOINT_LAST_TAG, PINPOINT_MAP }

    private final Servo servo;
    private final Limelight3A camera;
    private final InitializePinpoint pinpoint;
    private final Tracker tracker = new Tracker();
    private long frameId;
    private boolean cameraRelative;
    private double homeStarted;
    private double lastCameraTime = Double.NEGATIVE_INFINITY;
    private double lastCameraArrival = Double.NEGATIVE_INFINITY;
    private int rawTags;
    private double captureAge = Double.NaN;
    private String frameStatus = "Waiting";
    private double nextDiagnosticTime;
    private Source loggedSource;

    public PollenTrackingTurret(HardwareMap hardwareMap, InitializePinpoint pinpoint) {
        this.pinpoint = pinpoint;
        servo = initializeServo(hardwareMap);
        homeStarted = System.nanoTime() * 1e-9;
        camera = TRACKING_MODE == TrackingMode.PINPOINT_ONLY ? null : hardwareMap.tryGet(Limelight3A.class, "limelight");
    }

    static Servo initializeServo(HardwareMap hardwareMap) {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        servo.setPwmRange(SERVO_PWM_RANGE);
        servo.setDirection(SERVO_DIRECTION);
        servo.setPosition(HOME);
        return servo;
    }

    public void start() {
        if (TRACKING_MODE != TrackingMode.LIMELIGHT_ONLY) frameId = pinpoint.getPoseFrameId();
        if (camera != null) {
            camera.pipelineSwitch(PIPELINE);
            camera.start();
        }
    }

    /** The OpMode updates Pinpoint once before calling this method. */
    public void update() {
        double now = System.nanoTime() * 1e-9;
        boolean cameraOnly = TRACKING_MODE == TrackingMode.LIMELIGHT_ONLY;
        Pose current = cameraOnly ? null : readPinpointPose();
        if (current != null && !current.valid()) current = null;
        if (TRACKING_MODE == TrackingMode.PINPOINT_ONLY && current == null) {
            tracker.clearHistory();
            tracker.step(now, null);
            rawTags = 0;
            captureAge = Double.NaN;
            frameStatus = "Pinpoint unavailable";
            logTracking(now, null);
            return;
        }
        boolean useCameraFrame = current == null;
        if (cameraRelative != useCameraFrame) {
            tracker.clearPose();
            cameraRelative = useCameraFrame;
        }
        tracker.record(now, current);
        if (now - homeStarted < HOME_SETTLE_SECONDS) {
            tracker.step(now, null);
            frameStatus = "Homing";
            logTracking(now, current);
            return;
        }
        readCamera(now);
        if (cameraRelative) tracker.stepCameraOnly(now);
        else tracker.step(now, current);
        double position = servoPosition(tracker.command);
        if (Math.abs(position - servo.getPosition()) >= 0.0001) servo.setPosition(position);
        logTracking(now, current);
    }

    private Pose readPinpointPose() {
        if (frameId != pinpoint.getPoseFrameId()) {
            frameId = pinpoint.getPoseFrameId();
            tracker.clearPose();
        }
        Pose2D pose = pinpoint.getPose();
        return pose == null ? null : new Pose(pose.getX(DistanceUnit.METER),
                pose.getY(DistanceUnit.METER), pose.getHeading(AngleUnit.RADIANS));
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
        if (atCapture == null || servoSample == null || servoSample.time < homeStarted + HOME_SETTLE_SECONDS) {
            frameStatus = "Waiting for tracking history";
            return;
        }
        List<FiducialResult> tags = result.getFiducialResults();
        Observation best = null;
        if (tags != null) {
            rawTags = tags.size();
            for (FiducialResult tag : tags) {
                Observation candidate = readTag(tag, atCapture.pose, servoSample.command);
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

    private static Observation readTag(FiducialResult tag, Pose pose, double turretDegrees) {
        if (tag == null) return null;
        int id = tag.getFiducialId();
        Pose3D cameraPose = tag.getTargetPoseCameraSpace();
        if (cameraPose == null || cameraPose.getPosition() == null || cameraPose.getOrientation() == null) return null;
        Position position = cameraPose.getPosition().toUnit(DistanceUnit.METER);
        YawPitchRollAngles angles = cameraPose.getOrientation();
        return projectTag(id, new Vector(position.x, position.y, position.z),
                angles.getYaw(AngleUnit.RADIANS), angles.getPitch(AngleUnit.RADIANS),
                angles.getRoll(AngleUnit.RADIANS), pose, turretDegrees);
    }

    static Observation projectTag(int id, Vector tag, double yaw, double pitch, double roll,
                                  Pose pose, double turretDegrees) {
        int index = id - 38;
        if (index < 0 || index >= 8 || !tag.valid() || tag.z <= 0.15 || tag.z > 4.5) return null;
        Vector down = new Vector(0, 1, 0).rotate(yaw, pitch, roll);
        Vector inward = new Vector(0, 0, 1).rotate(yaw, pitch, roll);
        double downUp = cameraToTurret(down).z;
        double inwardUp = cameraToTurret(inward).z;
        if (!(Math.abs(downUp) >= Math.sin(Math.toRadians(25))
                && Math.abs(downUp) <= Math.sin(Math.toRadians(35))
                && inwardUp >= 0.60 && inward.dot(tag) > 0)) return null;

        boolean tagCellUp = downUp > 0;
        boolean tagOnAudienceCell = index < 4;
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
        Vector chassisRelative = pivotToOpening.rotate(turretAngle, 0, 0);
        // Pinpoint can carry the camera target through a dropout. Its field map never vetoes live vision.
        Vector aim = pose == null ? chassisRelative : pose.toField(PIVOT.plus(chassisRelative));
        return new Observation(id, audience, aim, tag.dot(tag), error);
    }

    private static Vector cameraToTurret(Vector camera) {
        return new Vector(camera.z, -camera.x, -camera.y).rotate(CAMERA_YAW, -CAMERA_PITCH_UP, 0);
    }

    public double getMappedOpeningDistanceInches(double robotXInches, double robotYInches) {
        return mappedOpeningDistanceInches(robotXInches, robotYInches, Boolean.TRUE.equals(tracker.row));
    }

    static double mappedOpeningDistanceInches(double robotXInches, double robotYInches, boolean audience) {
        double openingY = audience ? BLUE_AUDIENCE_Y_INCHES : BLUE_OPPOSITE_Y_INCHES;
        return Math.hypot(BLUE_HIVE_X_INCHES - robotXInches, openingY - robotYInches);
    }

    public void addTelemetry(Telemetry telemetry) {
        boolean cameraOnly = cameraRelative;
        telemetry.addData("POLLEN target", "BLUE / %s / %s", TRACKING_MODE, tracker.source);
        telemetry.addData("Aim command", "%.1f / %.1f deg%s", tracker.command, tracker.goal,
                tracker.source == Source.HOLD ? "" : tracker.wrapping ? " (wrapping)"
                        : tracker.atLimit ? " (travel limit)" : "");
        telemetry.addData("Servo command", "%.3f", servoPosition(tracker.command));
        telemetry.addData("HIVE opening", tracker.row == null ? "Unknown"
                : tracker.row ? "Audience" : "Opposite");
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
                Vector map = mapOpening(tracker.accepted.audience);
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
        Vector map = accepted == null || cameraRelative ? null : mapOpening(accepted.audience);
        RobotLog.ii("PollenTracking", "%.3fs mode=%s source=%s cell=%s poseIn=(%.2f,%.2f) headingDeg=%.2f "
                        + "servo=%.4f commandDeg=%.2f goalDeg=%.2f wrap=%b limit=%b aimIn=(%.2f,%.2f) "
                        + "frame=%s tags=%d captureMs=%.1f acceptedId=%d acceptedAgeMs=%.1f residualIn=(%.2f,%.2f)",
                now - homeStarted, TRACKING_MODE, tracker.source, tracker.row == null ? "unknown" : tracker.row ? "audience" : "opposite",
                pose == null ? Double.NaN : DistanceUnit.METER.toInches(pose.x),
                pose == null ? Double.NaN : DistanceUnit.METER.toInches(pose.y),
                pose == null ? Double.NaN : Math.toDegrees(pose.heading),
                servoPosition(tracker.command), tracker.command, tracker.goal, tracker.wrapping, tracker.atLimit,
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

    static Vector mapOpening(boolean audience) {
        return new Vector(DistanceUnit.METER.fromInches(BLUE_HIVE_X_INCHES),
                DistanceUnit.METER.fromInches(audience ? BLUE_AUDIENCE_Y_INCHES : BLUE_OPPOSITE_Y_INCHES),
                OPENING_HEIGHT);
    }

    static Vector turretPivotOffset(double leftMm, double backMm) {
        // Robot coordinates are forward, left, up in meters.
        return new Vector(-backMm / 1000.0, leftMm / 1000.0, 0.21873);
    }

    static double servoPosition(double turretDegrees) {
        return clamp(HOME - turretDegrees / DEGREES_PER_SERVO_UNIT, 0.0, 1.0);
    }

    static double commandedPulseMicros(double position) {
        double fraction = SERVO_DIRECTION == Servo.Direction.FORWARD ? position : 1.0 - position;
        return SERVO_PWM_RANGE.usPulseLower
                + fraction * (SERVO_PWM_RANGE.usPulseUpper - SERVO_PWM_RANGE.usPulseLower);
    }

    static final class Tracker {
        private final ArrayDeque<Sample> history = new ArrayDeque<>();
        Boolean row;
        Observation accepted;
        private double acceptedAt = Double.NEGATIVE_INFINITY;
        private double lastObservation = Double.NEGATIVE_INFINITY;
        private double lastStep = Double.NaN;
        private Vector aim;
        private Vector visionOpening;
        private double continuousGoal = Double.NaN;
        private double pastLimitSince = Double.NaN;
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

        void clearTarget() {
            row = null;
            accepted = null;
            acceptedAt = Double.NEGATIVE_INFINITY;
            aim = null;
            visionOpening = null;
            nearHinge = false;
            nearOpening = false;
            clearBearingRoute();
            wrapSettledAt = Double.NEGATIVE_INFINITY;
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
            selectOpening(observation.audience);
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
            pastLimitSince = Double.NaN;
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
            stepTowards(now, dt, CAMERA_AIM_PIVOT, visionOpening, 0);
        }

        void step(double now, Pose pose) {
            double dt = beginStep(now);
            if (pose == null) {
                hold();
                return;
            }
            // Before a vision lock only, use the half of the field the robot occupies.
            if (accepted == null && Math.abs(pose.y - CENTER) > 0.0508) selectOpening(pose.y < CENTER);
            Vector pivot = pose.toField(PIVOT);
            Vector hinge = new Vector(mapOpening(true).x, CENTER, 0);
            nearHinge = hinge.distance(pivot) < (nearHinge ? 0.60 : 0.45);
            double age = now - acceptedAt;
            if (row == null || (nearHinge && age > VISION_LOSS_SECONDS)) {
                hold();
                return;
            }
            Vector target = mapOpening(row);
            source = Source.PINPOINT_MAP;
            // Keep the same corrected field point for the sweep while recomputing its bearing.
            if (visionOpening != null && (age <= REMEMBER_SECONDS || wrapping)) {
                target = visionOpening;
                source = age <= VISION_LOSS_SECONDS ? Source.LIMELIGHT : Source.PINPOINT_LAST_TAG;
            } else {
                visionOpening = null;
            }
            stepTowards(now, dt, pivot, target, Math.toDegrees(pose.heading));
        }

        private void stepTowards(double now, double dt, Vector pivot, Vector target, double headingDegrees) {
            aim = aim == null || source == Source.LIMELIGHT ? target
                    : aim.mix(target, 1 - Math.exp(-dt / 0.12));
            double openingHoldDistance = nearOpening ? 0.35 : 0.30;
            nearOpening = pivot.distance(aim) < openingHoldDistance
                    || pivot.distance(target) < openingHoldDistance;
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
                if (Math.abs(continuousGoal) > TRAVEL_DEGREES) {
                    continuousGoal -= Math.copySign(360, continuousGoal);
                }
                wrapping = Math.abs(continuousGoal - command) > 180;
            } else {
                continuousGoal += Math.IEEEremainder(bearing - continuousGoal, 360);
            }
            // A clear crossing wraps immediately. A small one must persist through camera and pose noise.
            double beyondLimit = Math.abs(continuousGoal) - TRAVEL_DEGREES;
            if (wrapping || beyondLimit <= WRAP_STEADY_MARGIN_DEGREES) {
                pastLimitSince = Double.NaN;
            } else if (Double.isNaN(pastLimitSince)) {
                pastLimitSince = now;
            }
            if (!wrapping && (beyondLimit > WRAP_MARGIN_DEGREES
                    || now - pastLimitSince >= WRAP_STEADY_SECONDS)) {
                continuousGoal -= Math.copySign(360, continuousGoal);
                pastLimitSince = Double.NaN;
                wrapping = true;
            }
            atLimit = Math.abs(continuousGoal) > TRAVEL_DEGREES;
            goal = clamp(continuousGoal, -TRAVEL_DEGREES, TRAVEL_DEGREES);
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
            double acceleration = SHAFT_ACCEL * GEAR_RATIO;
            double desiredSpeed = Math.copySign(Math.min(SHAFT_SPEED * GEAR_RATIO,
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
