package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.driveTrain.RobotCentricDrive;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;

/** Runs the shared drivetrain and intake controllers in one TeleOp loop. */
@Disabled
@TeleOp(name = "Robot Centric Drive + Intake Motor + Intake Servos + Single ONLY", group = "Intake Test")
public class RobotCentricANDIntakeMotorANDIntakeServo extends LinearOpMode {
    @Override
    public void runOpMode() {
        RobotCentricDrive drive = new RobotCentricDrive(hardwareMap);
        try {
            IntakeMotor intakeMotor = new IntakeMotor(hardwareMap);
            IntakeServos intakeServos = new IntakeServos(hardwareMap);
            try {
                telemetry.addData("Status", "Initialized");
                drive.addInitializationTelemetry(telemetry);
                telemetry.addLine("GP1: Left stick moves. Right stick X turns.");
                telemetry.addLine("GP1: A toggles intake and transfer. Hold right trigger to reverse both.");
                telemetry.addLine("Intake runs at 100% power when on.");
                telemetry.addLine("Servos: X 0.45 / 0.37; Y 0.52 / 0.00; hold D-pad left/right to adjust.");
                telemetry.update();
                waitForStart();

                while (opModeIsActive()) {
                    drive.update(gamepad1);
                    intakeMotor.update(gamepad1);
                    intakeServos.update(gamepad1);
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
