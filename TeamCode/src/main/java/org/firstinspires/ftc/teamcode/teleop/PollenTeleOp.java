package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.driveTrain.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelStopper;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;
import org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance;

@TeleOp(name = "POLLEN TeleOp", group = "Single Combined TeleOp")
public class PollenTeleOp extends LinearOpMode {
    private static final Alliance ALLIANCE = Alliance.BLUE;
    private static final int FINE_RPM_STEP = 25;
    private static final int COARSE_RPM_STEP = 50;

    private int selectedRpm = FlywheelMotor.MAX_SHOT_RPM;
    private boolean calibratingFlywheel;

    @Override
    public void runOpMode() {
        InitializePinpoint pinpoint = new InitializePinpoint(hardwareMap);
        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, pinpoint);
        PollenTurret turret = new PollenTurret(hardwareMap, pinpoint, ALLIANCE);
        FlywheelMotor flywheel = FlywheelMotor.forEncoderRpm(hardwareMap);
        FlywheelStopper stopper = new FlywheelStopper(hardwareMap, false);
        IntakeMotor intake = new IntakeMotor(hardwareMap);
        IntakeServos intakeServos = new IntakeServos(hardwareMap);

        try {
            while (opModeInInit()) {
                updateSelectedRpm();
                telemetry.addData("Target HIVE", ALLIANCE);
                drive.addInitializationTelemetry(telemetry);
                telemetry.addLine("A/Cross toggles intake and transfer. Hold right trigger to reverse both.");
                telemetry.addLine("X/Square extends intake. Y/Triangle switches between POLLEN and NECTAR heights.");
                telemetry.addLine("Left trigger toggles flywheel. Hold B/Circle to open the stopper.");
                telemetry.addLine("While flywheel is off, click right stick for full-RPM calibration.");
                telemetry.addData("D-pad left/right", "-/+ %d RPM. Hold right bumper for %d RPM steps.",
                        FINE_RPM_STEP, COARSE_RPM_STEP);
                telemetry.addData("Flywheel selected", "%d RPM", selectedRpm);
                flywheel.addInitializationTelemetry(telemetry);
                telemetry.update();
                idle();
            }

            waitForStart();
            if (isStopRequested()) return;

            turret.start();
            long startNanos = System.nanoTime();
            while (opModeIsActive()) {
                pinpoint.update();
                drive.update(gamepad1);
                intake.update(gamepad1);
                intakeServos.update(gamepad1);
                turret.update();

                updateSelectedRpm();
                if (gamepad1.rightStickButtonWasPressed() && !flywheel.isRunning()) {
                    calibratingFlywheel = !calibratingFlywheel;
                }
                if (calibratingFlywheel) {
                    flywheel.updateForCalibration(gamepad1, selectedRpm);
                } else {
                    flywheel.updateForRpm(gamepad1, selectedRpm, stopper.isOpen());
                }
                stopper.update(gamepad1);

                double hubVolts = intake.getHubVoltage();
                if (calibratingFlywheel) {
                    flywheel.logTuningSample(startNanos, hubVolts, stopper.isOpen());
                    telemetry.addLine("Flywheel calibration active. Wait for READY TO FEED.");
                }
                Pose2D pose = pinpoint.getPose();
                if (pose != null && turret.getSelectedAudienceCell() != null) {
                    telemetry.addData("Flywheel range", "%.1f in",
                            turret.getMappedOpeningDistanceInches(
                                    pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH)));
                }
                telemetry.addData("Flywheel selected", "%d RPM", selectedRpm);
                drive.addTelemetry(telemetry);
                turret.addTelemetry(telemetry);
                intake.addTelemetry(telemetry, hubVolts);
                intakeServos.addTelemetry(telemetry);
                stopper.addTelemetry(telemetry);
                flywheel.addTelemetry(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            flywheel.stop();
            stopper.stop();
            intake.stop();
            intakeServos.stop();
            drive.stop();
            turret.stop();
        }
    }

    private void updateSelectedRpm() {
        boolean left = gamepad1.dpadLeftWasPressed();
        boolean right = gamepad1.dpadRightWasPressed();
        if (left == right) return;
        int step = gamepad1.right_bumper ? COARSE_RPM_STEP : FINE_RPM_STEP;
        selectedRpm = Math.max(0, Math.min(FlywheelMotor.MAX_SHOT_RPM, selectedRpm + (right ? step : -step)));
    }
}
