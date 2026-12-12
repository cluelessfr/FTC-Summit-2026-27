package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.driveTrain.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelStopper;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;

/** Runs the shared drivetrain and intake controllers in one TeleOp loop. */
@Disabled
@TeleOp(name = "Field Centric Drive + Intake Motor + Intake Servos + Flywheel Stopper + Flywheel + Single", group = "Single Combined TeleOp")
public class FieldCentricANDIntakeMotorANDIntakeServoANDFlywheelStopperANDFlywheelSINGLE extends LinearOpMode {
    @Override
    public void runOpMode() {
        InitializePinpoint pinpoint = new InitializePinpoint(hardwareMap);
        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, pinpoint);
        try {
            IntakeMotor intakeMotor = new IntakeMotor(hardwareMap);
            IntakeServos intakeServos = new IntakeServos(hardwareMap);
            FlywheelMotor flywheelMotor = new FlywheelMotor(hardwareMap);
            FlywheelStopper flywheelStopper = new FlywheelStopper(hardwareMap);
            try {
                telemetry.addData("Status", "Initialized");
                drive.addInitializationTelemetry(telemetry);
                telemetry.addLine("GP1: left stick moves, right stick X turns.");
                telemetry.addLine("GP1: A toggles intake and transfer. Hold right trigger to reverse both.");
                intakeMotor.addTelemetry(telemetry);
                telemetry.addLine("Servos: X 0.45 / 0.37; Y 0.52 / 0.00; hold D-pad left/right to adjust.");
                telemetry.update();
                waitForStart();

                while (opModeIsActive()) {
                    pinpoint.update();
                    drive.update(gamepad1);
                    intakeMotor.update(gamepad1);
                    intakeServos.update(gamepad1);
                    flywheelMotor.update(gamepad1);
                    flywheelStopper.update(gamepad1);
                    drive.addTelemetry(telemetry);
                    intakeMotor.addTelemetry(telemetry);
                    telemetry.update();
                }
            } finally {
                intakeMotor.stop();
                intakeServos.stop();
            }
        } finally {
            drive.stop();
        }
    }
}
