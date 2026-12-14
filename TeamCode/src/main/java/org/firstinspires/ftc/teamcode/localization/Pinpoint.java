package org.firstinspires.ftc.teamcode.localization;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.OptionalDouble;

public class Pinpoint {

    public static final double DEFAULT_FIELD_HEADING_RADIANS = 0.0;
    public static final double FIELD_CENTER_INCHES = 72.0;

    private final GoBildaPinpointDriver pinpoint;
    private final boolean autonomousPoseRestored;
    private final String defaultStartLabel;
    private final double xPodOffsetMm;
    private final double yPodOffsetMm;
    private long poseFrameId;
    private long poseSampleNanos;

    public Pinpoint(HardwareMap hardwareMap, PinpointConfig config) {
        this(hardwareMap, config, FIELD_CENTER_INCHES, FIELD_CENTER_INCHES);
    }

    public Pinpoint(HardwareMap hardwareMap, PinpointConfig config, double defaultXInches, double defaultYInches) {
        this(hardwareMap, config, defaultXInches, defaultYInches, true);
    }

    public static Pinpoint forTurnCalibration(HardwareMap hardwareMap, PinpointConfig config) {
        return new Pinpoint(hardwareMap, config, FIELD_CENTER_INCHES, FIELD_CENTER_INCHES, false);
    }

    private Pinpoint(HardwareMap hardwareMap, PinpointConfig config, double defaultXInches, double defaultYInches,
                               boolean initializeFieldPose) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        defaultStartLabel = defaultXInches == FIELD_CENTER_INCHES && defaultYInches == FIELD_CENTER_INCHES
                ? "FIELD CENTER" : "OPMODE DEFAULT";

        DistanceUnit offsetUnits = config.offsetUnits.get();
        xPodOffsetMm = DistanceUnit.MM.fromUnit(offsetUnits, config.xPodOffset.get());
        yPodOffsetMm = DistanceUnit.MM.fromUnit(offsetUnits, config.yPodOffset.get());
        pinpoint.setOffsets(xPodOffsetMm, yPodOffsetMm, DistanceUnit.MM);
        OptionalDouble ticksPerUnit = config.ticksPerUnit.get();
        if (ticksPerUnit.isPresent()) {
            pinpoint.setEncoderResolution(ticksPerUnit.getAsDouble(), config.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(config.podType.get());
        }
        pinpoint.setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get());

        autonomousPoseRestored = initializeFieldPose && LatestPose.getHasPose();
        if (autonomousPoseRestored) {
            DistanceUnit autoUnits = config.globalDistanceUnit.get();
            pinpoint.setPosX(LatestPose.getX(), autoUnits);
            pinpoint.setPosY(LatestPose.getY(), autoUnits);
            pinpoint.setHeading(LatestPose.getHeading(), AngleUnit.RADIANS);
            LatestPose.clearPose();
        } else if (initializeFieldPose) {
            pinpoint.setPosX(defaultXInches, DistanceUnit.INCH);
            pinpoint.setPosY(defaultYInches, DistanceUnit.INCH);
            pinpoint.setHeading(DEFAULT_FIELD_HEADING_RADIANS, AngleUnit.RADIANS);
        }

        update();
    }

    public void update() {
        long readStarted = System.nanoTime();
        pinpoint.update();
        poseSampleNanos = readStarted + (System.nanoTime() - readStarted) / 2;
    }

    /** Estimate the time the cached bulk sample was read, in the monotonic clock. */
    public long getPoseSampleNanos() {
        return poseSampleNanos;
    }

    /** Cached pose only; the OpMode remains responsible for update(). */
    public Pose2D getPose() {
        return isReady() ? pinpoint.getPosition() : null;
    }

    public long getPoseFrameId() { return poseFrameId; }

    public boolean hasRestoredAutonomousPose() {
        return autonomousPoseRestored;
    }

    public double getXInches() {
        return pinpoint.getPosX(DistanceUnit.INCH);
    }

    public double getYInches() {
        return pinpoint.getPosY(DistanceUnit.INCH);
    }

    public double getHeadingRadians() {
        return pinpoint.getHeading(AngleUnit.RADIANS);
    }

    public double getHeadingVelocityDegreesPerSecond() {
        return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
    }

    public double getXVelocityInches() {
        return pinpoint.getVelX(DistanceUnit.INCH);
    }

    public double getYVelocityInches() {
        return pinpoint.getVelY(DistanceUnit.INCH);
    }

    public boolean isReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    public double getXPodOffset() {
        return xPodOffsetMm;
    }

    public double getYPodOffset() {
        return yPodOffsetMm;
    }

    /** Reseed field localization at a measured robot pose without recalibrating the IMU. */
    public void resetFieldPose(Pose2D fieldPose) {
        pinpoint.setPosition(fieldPose);
        poseFrameId++;
        update();
    }

    public void resetPositionAndIMU() {
        pinpoint.resetPosAndIMU();
        poseFrameId++;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Pinpoint", "%s; start: %s", pinpoint.getDeviceStatus(),
                autonomousPoseRestored ? "AUTO" : defaultStartLabel);
        telemetry.addData("Position X / Y (in)", "%.1f / %.1f", getXInches(), getYInches());
        telemetry.addData("Field heading (deg)", "%.1f", Math.toDegrees(getHeadingRadians()));
    }
}
