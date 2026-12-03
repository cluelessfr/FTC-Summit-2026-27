
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.driveTrain.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelStopper;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;
import org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance;

@TeleOp(name = "Pollen Tracking Test", group = "Test")
public class PollenTrackingTest extends LinearOpMode {
    private static final Alliance ALLIANCE = Alliance.BLUE;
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
                telemetry.addLine("Run the transfer forward to estimate the load before holding B/Circle.");
                telemetry.addLine("Hold B/Circle to spin up and feed once measured RPM is ready.");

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

                double distanceInches = pinpoint.isReady()
                        ? turret.getMappedOpeningDistanceInches(
                        pinpoint.getXInches(),
                        pinpoint.getYInches())
                        : Double.NaN;

                Boolean audience = turret.getSelectedAudienceCell();
                FlywheelMotor.HiveSide side = audience == null ? null
                        : audience ? FlywheelMotor.HiveSide.AUDIENCE : FlywheelMotor.HiveSide.BACK;
                flywheelMotor.updateForTracking(
                        gamepad1,
                        pinpoint.getPose(),
                        side,
                        distanceInches,
                        intakeMotor.getForwardTransferCurrentAmps(),
                        flywheelStopper.isOpen());

                flywheelStopper.update(
                        gamepad1,
                        flywheelMotor.isReadyToFeed());

                turret.addTelemetry(telemetry);
                flywheelStopper.addTelemetry(telemetry);
                flywheelMotor.addTelemetry(telemetry);
                intakeMotor.addTelemetry(telemetry);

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
