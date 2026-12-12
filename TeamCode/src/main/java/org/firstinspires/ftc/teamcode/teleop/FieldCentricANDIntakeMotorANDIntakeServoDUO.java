package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.driveTrain.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;

/** Runs the shared drivetrain and intake controllers in one TeleOp loop. */
@Disabled
@TeleOp(name = "Field Centric Drive + Intake Motor + Intake Servos + Duo ONLY", group = "Duo Combined Teleop")
public class FieldCentricANDIntakeMotorANDIntakeServoDUO extends LinearOpMode {

    @Override
    public void runOpMode() {
        InitializePinpoint pinpoint = new InitializePinpoint(hardwareMap);
        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, pinpoint);
        try {
            IntakeMotor intakeMotor = new IntakeMotor(hardwareMap);
            IntakeServos intakeServos = new IntakeServos(hardwareMap);
            FlywheelMotor flywheelMotor = new FlywheelMotor(hardwareMap);
            try {
                telemetry.addData("Status", "Initialized; waiting for Start");
                drive.addInitializationTelemetry(telemetry);
                telemetry.addLine("GP2: A toggles intake and transfer. Hold right trigger to reverse both.");
                telemetry.addLine("GP1 controls the intake servo.");
                intakeMotor.addTelemetry(telemetry);
                intakeServos.addTelemetry(telemetry);
                flywheelMotor.addTelemetry(telemetry);
                telemetry.update();
                waitForStart();

                while (opModeIsActive()) {
                    pinpoint.update();
                    drive.update(gamepad1);
                    intakeMotor.update(gamepad2);
                    intakeServos.update(gamepad1);
                    flywheelMotor.update(gamepad2);
                    drive.addTelemetry(telemetry);
                    intakeMotor.addTelemetry(telemetry);
                    intakeServos.addTelemetry(telemetry);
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
