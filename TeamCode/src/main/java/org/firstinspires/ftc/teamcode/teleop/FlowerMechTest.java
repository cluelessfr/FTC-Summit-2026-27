package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.intakeTest.FlowerMech;
import org.firstinspires.ftc.teamcode.driveTrain.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeServos;
import org.firstinspires.ftc.teamcode.localization.InitializePinpoint;

@TeleOp(name = "Flower Mech ONLY", group = "Test")
public class FlowerMechTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        FlowerMech flowerMech = new FlowerMech(hardwareMap);
        InitializePinpoint pinpoint = new InitializePinpoint(hardwareMap);
        FieldCentricDrive drive = new FieldCentricDrive(hardwareMap, pinpoint);
        IntakeMotor intakeMotor = new IntakeMotor(hardwareMap);
        IntakeServos intakeServos = new IntakeServos(hardwareMap);

        try {
            telemetry.addLine("Tap GP1 D-pad up to extend or down to retract for 2.6 seconds.");
            telemetry.addLine("Hold D-pad left to retract or right to extend manually.");
            telemetry.addLine("Start with the flower mechanism in.");
            telemetry.addLine("GP1 left stick moves, right stick turns, right-stick click resets heading.");
            flowerMech.addTelemetry(telemetry);
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                pinpoint.update();
                drive.update(gamepad1, gamepad1.right_stick_button);
                flowerMech.update(gamepad1);
                drive.addTelemetry(telemetry);
                flowerMech.addTelemetry(telemetry);
                intakeMotor.update(gamepad1);
                intakeServos.update(gamepad1);
                telemetry.update();
                idle();
            }
        } finally {
            flowerMech.stop();
            drive.stop();
        }
    }
}
