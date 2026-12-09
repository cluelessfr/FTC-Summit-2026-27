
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

@TeleOp(name = "Pollen Tracking Test", group = "Test")
public class PollenTrackingTest extends LinearOpMode {
    private static final Alliance ALLIANCE = Alliance.BLUE;
    // Allow current and supply voltage transients to settle before counting again.
    private static final long LOAD_RECOVERY_NANOS = 350_000_000L;
    private static final double DEFAULT_X_INCHES = InitializePinpoint.FIELD_CENTER_INCHES;
    private static final double DEFAULT_Y_INCHES = InitializePinpoint.FIELD_CENTER_INCHES;

    @Override
    public void runOpMode() {
        InitializePinpoint pinpoint = new InitializePinpoint(
                hardwareMap, DEFAULT_X_INCHES, DEFAULT_Y_INCHES);

        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, pinpoint);
        PollenTurret turret = new PollenTurret(hardwareMap, pinpoint, ALLIANCE);

        FlywheelMotor flywheelMotor =
                new FlywheelMotor(hardwareMap, FlywheelMotor.Alliance.valueOf(ALLIANCE.name()));

        FlywheelStopper flywheelStopper =
                new FlywheelStopper(hardwareMap, false);

        try {
            IntakeMotor intakeMotor = new IntakeMotor(hardwareMap);
            IntakeServos intakeServos = new IntakeServos(hardwareMap);
            TransferLoadPredictor loadPredictor = new TransferLoadPredictor();
            int ballCount = -1;
            boolean feedInProgress = false;
            long resumeEstimateAt = Long.MIN_VALUE;
            long voltageQuietSince = -1;

            while (opModeInInit()) {
                telemetry.addData("Target HIVE", ALLIANCE);

                if (pinpoint.hasRestoredAutonomousPose()) {
                    telemetry.addLine("Using saved Auto pose");
                } else {
                    telemetry.addData("Start pose",
                            "(%.0f in, %.0f in), facing the blue wall",
                            DEFAULT_X_INCHES, DEFAULT_Y_INCHES);
                }

                drive.addInitializationTelemetry(telemetry);
                flywheelMotor.addInitializationTelemetry(telemetry);
                telemetry.addLine("Flywheel: left trigger toggles on/off.");
                telemetry.addLine("Transfer current and quiet Hub voltage estimate load. Count locks during feeding.");
                telemetry.addLine("Hold B/Circle to open the stopper. Check flywheel RPM and aim before feeding.");

                telemetry.update();
                idle();
            }

            waitForStart();
            if (isStopRequested()) return;

            turret.start();

            while (opModeIsActive()) {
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
                    // Keep the last confirmed pre-feed count. No current or
                    // voltage samples taken while feeding can change it.
                    feedInProgress = true;
                } else if (feedInProgress) {
                    // The old count is no longer valid once balls have left.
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

                // Driver-only stopper control. Update the actual command before
                // the flywheel so its 0.2-second timer starts on the same loop.
                flywheelStopper.update(gamepad1);
                flywheelMotor.updateForTrackingWithBallCount(
                        gamepad1,
                        pose,
                        side,
                        distanceInches,
                        ballCount,
                        flywheelStopper.isOpen());

                telemetry.addData("Estimated balls in transfer",
                        ballCount < 0 ? "Unavailable (4-ball RPM)" : Integer.toString(ballCount));
                telemetry.addData("Load estimate", feedInProgress ? "Locked for shot"
                        : now < resumeEstimateAt ? "Settling after feed" : "Estimating");
                telemetry.addData("Hub voltage evidence", !feedInProgress && now >= resumeEstimateAt
                        && voltageUsable ? "Enabled" : "Ignored");

                if (pose != null) {
                    telemetry.addData("Pinpoint pose", "(%.1f, %.1f) in / %.1f deg",
                            pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                            pose.getHeading(AngleUnit.DEGREES));
                } else {
                    telemetry.addData("Pinpoint pose", "Waiting for pose");
                }
                flywheelMotor.addShotSelectionTelemetry(telemetry);
                turret.addTelemetry(telemetry);
                flywheelStopper.addTelemetry(telemetry);
                flywheelMotor.addTelemetry(telemetry);
                intakeMotor.addTelemetry(telemetry, loadSample);

                if (Double.isFinite(distanceInches)) {
                    telemetry.addData("Flywheel range", "%.1f in", distanceInches);
                }

                drive.addTelemetry(telemetry);
                telemetry.update();
                idle();
            }

        } finally {
            flywheelMotor.stop();
            flywheelStopper.stop();
            drive.stop();
            turret.stop();
        }
    }
}
