package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.turret.TurretServo;

@Disabled
@TeleOp(name = "POLLEN Servo ONLY", group = "Test")
public class PollenServoTest extends LinearOpMode {
    private static final int COARSE_STEP_US = 17;

    @Override
    public void runOpMode() {
        TurretServo.Calibration calibration = TurretServo.POLLEN;
        TurretServo servo = new TurretServo(hardwareMap, calibration);
        int home = (int) Math.round(calibration.pulseMicrosForPosition(calibration.homePosition()));
        int minPulse = calibration.commandedPulseMicros(0);
        int maxPulse = calibration.commandedPulseMicros(1);
        int pulse = home;

        telemetry.addData("Expected servo", TurretServo.POLLEN_SERVO_MODEL);
        telemetry.addLine("GP1 D-pad left/right: one 17 us step per press.");
        telemetry.addLine("Hold right bumper for 1 us steps. D-pad up returns to home.");
        telemetry.addData("Home command", "%d us", home);
        telemetry.update();
        waitForStart();

        boolean lastLeft = gamepad1.dpad_left;
        boolean lastRight = gamepad1.dpad_right;
        boolean lastUp = gamepad1.dpad_up;
        while (opModeIsActive()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean up = gamepad1.dpad_up;
            int step = gamepad1.right_bumper ? 1 : COARSE_STEP_US;
            int nextPulse = pulse;
            if (up && !lastUp) {
                nextPulse = home;
            } else if (left && !lastLeft && !right) {
                nextPulse = Math.max(minPulse, pulse - step);
            } else if (right && !lastRight && !left) {
                nextPulse = Math.min(maxPulse, pulse + step);
            }
            lastLeft = left;
            lastRight = right;
            lastUp = up;
            double position = calibration.positionForPulseMicros(nextPulse);
            double modeledAngle = calibration.angleForPulseMicros(nextPulse);
            if (nextPulse != pulse) {
                int direction = Integer.compare(nextPulse, pulse);
                pulse = nextPulse;
                servo.setPosition(position);
                RobotLog.ii("PollenServoCalibration", "pulseUs=%d modeledDeg=%.2f pulseDirection=%+d",
                        pulse, modeledAngle, direction);
            }

            telemetry.addData("Servo command", "%d us", pulse);
            telemetry.addData("Modeled turret angle", "%.2f deg", modeledAngle);
            telemetry.update();
            idle();
        }
    }
}
