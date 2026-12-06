package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.turret.TurretServo;

@TeleOp(name = "POLLEN Servo Endpoints", group = "Test")
public class PollenServoEndpointsTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        TurretServo.Calibration calibration = TurretServo.POLLEN;
        TurretServo servo = new TurretServo(hardwareMap, calibration);
        double position = calibration.homePosition();

        telemetry.addLine("Keep the turret sweep clear.");
        telemetry.addLine("After START, tap GP1 D-pad left for 0 or right for 1.");
        telemetry.addData("Servo command", "%.2f (%d us)", position, Math.round(calibration.pulseMicrosForPosition(position)));
        telemetry.update();
        waitForStart();

        boolean lastLeft = gamepad1.dpad_left;
        boolean lastRight = gamepad1.dpad_right;
        while (opModeIsActive()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            if (left && !lastLeft && !right) {
                position = 0;
                servo.setPosition(position);
            } else if (right && !lastRight && !left) {
                position = 1;
                servo.setPosition(position);
            }
            lastLeft = left;
            lastRight = right;

            telemetry.addData("Servo command", "%.2f (%d us)", position, Math.round(calibration.pulseMicrosForPosition(position)));
            telemetry.update();
            idle();
        }
    }
}
