package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.driveTrain.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelStopper;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.intakeTest.TransferLoadPredictor;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;
import org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance;

@TeleOp(name = "Blue Alliance TeleOp", group = "Competition")
public class BlueAllianceTeleOp extends LinearOpMode {
    private static final Alliance ALLIANCE = Alliance.BLUE;
    private static final long LOAD_RECOVERY_NANOS = 350_000_000L;
    private static final double DEFAULT_X_INCHES = InitializePinpoint.FIELD_CENTER_INCHES;
    private static final double DEFAULT_Y_INCHES = InitializePinpoint.FIELD_CENTER_INCHES;

    @Override
    public void runOpMode() {
        InitializePinpoint pinpoint = new InitializePinpoint(
                hardwareMap, DEFAULT_X_INCHES, DEFAULT_Y_INCHES);
        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, pinpoint);
        if (pinpoint.hasRestoredAutonomousPose()) {
            drive.setDriveForwardHeadingRadians(
                    ALLIANCE == Alliance.BLUE ? Math.PI : 0.0
            );
        }
        PollenTurret turret = new PollenTurret(hardwareMap, pinpoint, ALLIANCE);
        FlywheelMotor flywheelMotor = new FlywheelMotor(hardwareMap,
                FlywheelMotor.Alliance.valueOf(ALLIANCE.name()));
        FlywheelStopper flywheelStopper = new FlywheelStopper(hardwareMap, false);
        IntakeMotor intakeMotor = new IntakeMotor(hardwareMap);
        IntakeServos intakeServos = new IntakeServos(hardwareMap);
        TransferLoadPredictor loadPredictor = new TransferLoadPredictor();

        int ballCount = -1;
        boolean feedInProgress = false;
        long resumeEstimateAt = Long.MIN_VALUE;
        long voltageQuietSince = -1;
        double idleHubVoltage = intakeMotor.getHubVoltage();

        try {
            while (opModeInInit()) {
                double sample = intakeMotor.getHubVoltage();
                if (Double.isFinite(sample) && sample > 0) {
                    idleHubVoltage = sample;
                }
                telemetry.addData("Flywheel INIT voltage", Double.isFinite(idleHubVoltage) && idleHubVoltage > 0
                        ? String.format("%.2f V", idleHubVoltage) : "Unavailable");
                telemetry.addData("Target HIVE", ALLIANCE);
                if (pinpoint.hasRestoredAutonomousPose()) {
                    telemetry.addLine("Using saved Auto pose");
                } else {
                    telemetry.addData("Start pose",
                            "(%.0f in, %.0f in), facing the blue wall",
                            DEFAULT_X_INCHES, DEFAULT_Y_INCHES);
                    telemetry.addLine("Confirm the physical start pose matches these coordinates.");
                }
                drive.addInitializationTelemetry(telemetry);
                flywheelMotor.addInitializationTelemetry(telemetry);
                telemetry.addLine("A/Cross: toggle intake and transfer. Right trigger: reverse.");
                telemetry.addLine("X/Square: extend intake. Y/Triangle: switch intake height.");
                telemetry.addLine("Left trigger: toggle flywheel. Hold B/Circle: open stopper.");
                telemetry.addLine("Heat-map RPM uses position and transfer count. Base RPM locks during feed.");
                telemetry.addLine("Check flywheel RPM and aim before feeding.");
                telemetry.update();
                idle();
            }

            waitForStart();
            if (isStopRequested()) return;
            turret.start();

            while (opModeIsActive()) {
                // One Pinpoint update supplies the drive, turret and RPM planner.
                pinpoint.update();
                drive.update(gamepad1);
                intakeMotor.update(gamepad1);
                intakeServos.update(gamepad1);
                turret.update();

                Pose2D pose = pinpoint.getPose();
                double distanceInches = pose != null
                        ? turret.getMappedOpeningDistanceInches(
                        pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH))
                        : Double.NaN;

                Boolean audience = turret.getSelectedAudienceCell();
                FlywheelMotor.HiveSide side = audience == null ? null
                        : audience ? FlywheelMotor.HiveSide.AUDIENCE : FlywheelMotor.HiveSide.BACK;
                IntakeMotor.LoadSample loadSample = intakeMotor.sampleLoad();
                double transferAmps = loadSample.forward ? loadSample.transferAmps : Double.NaN;
                long now = System.nanoTime();
                boolean feedRequested = gamepad1.circle;

                // Shared Hub voltage is evidence only when other major loads are quiet.
                boolean voltageQuiet = !drive.isApplyingPower() && !flywheelMotor.isRunning()
                        && gamepad1.left_trigger < 0.5 && !feedRequested;
                if (!voltageQuiet) {
                    voltageQuietSince = -1;
                } else if (voltageQuietSince == -1) {
                    voltageQuietSince = now;
                }
                boolean voltageUsable = voltageQuietSince != -1
                        && now - voltageQuietSince >= LOAD_RECOVERY_NANOS;

                if (feedRequested) {
                    // Freeze the pre-feed count throughout this shot.
                    feedInProgress = true;
                } else if (feedInProgress) {
                    feedInProgress = false;
                    loadPredictor.reset();
                    ballCount = -1;
                    resumeEstimateAt = now + LOAD_RECOVERY_NANOS;
                    voltageQuietSince = -1;
                } else if (now >= resumeEstimateAt) {
                    ballCount = loadPredictor.update(loadSample.timeNanos,
                            loadSample.intakeAmps, transferAmps,
                            voltageUsable ? loadSample.supplyVolts : Double.NaN);
                }

                flywheelStopper.update(gamepad1);
                flywheelMotor.updateForAllianceTeleOp(gamepad1, pose, side,
                        distanceInches, ballCount, idleHubVoltage, flywheelStopper.isOpen());

                telemetry.addData("Flywheel voltage trim", "+%.0f RPM (INIT)",
                        FlywheelMotor.voltageRpmTrim(idleHubVoltage));

                telemetry.addData("Estimated balls in transfer",
                        ballCount < 0 ? "Unavailable" : Integer.toString(ballCount));
                telemetry.addData("Load estimate", feedInProgress ? "Locked for shot"
                        : now < resumeEstimateAt ? "Settling after feed" : "Estimating");
                telemetry.addData("Hub voltage evidence", !feedInProgress && now >= resumeEstimateAt
                        && voltageUsable ? "Enabled" : "Ignored");
                if (pose != null) {
                    telemetry.addData("Pinpoint pose", "(%.1f, %.1f) in / %.1f deg",
                            pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                            pose.getHeading(AngleUnit.DEGREES));
                } else {
                    telemetry.addLine("Waiting for Pinpoint pose");
                }
                flywheelMotor.addShotSelectionTelemetry(telemetry);
                turret.addTelemetry(telemetry);
                flywheelStopper.addTelemetry(telemetry);
                flywheelMotor.addTelemetry(telemetry);
                intakeMotor.addTelemetry(telemetry, loadSample);
                intakeServos.addTelemetry(telemetry);
                if (Double.isFinite(distanceInches)) {
                    telemetry.addData("Flywheel range", "%.1f in", distanceInches);
                }
                drive.addTelemetry(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            flywheelStopper.stop();
            flywheelMotor.stop();
            intakeMotor.stop();
            intakeServos.stop();
            drive.stop();
            turret.stop();
        }
    }
}
