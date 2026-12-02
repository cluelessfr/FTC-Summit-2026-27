package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "POLLEN Servo ONLY", group = "Test")
public class PollenServoTest extends LinearOpMode {
    private static final int POSITION_STEPS = 100;

    @Override
    public void runOpMode() {
        Servo servo = PollenTrackingTurret.initializeServo(hardwareMap);
        int step = (int) Math.round(PollenTrackingTurret.HOME * POSITION_STEPS);

        telemetry.addLine("GP1 D-pad left/right: one 0.01 step per press.");
        telemetry.addData("Home command", "%.2f", PollenTrackingTurret.HOME);
        telemetry.update();
        waitForStart();

        boolean lastLeft = gamepad1.dpad_left;
        boolean lastRight = gamepad1.dpad_right;
        while (opModeIsActive()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            int nextStep = step;
            if (left && !lastLeft && !right) {
                nextStep = Math.max(0, step - 1);
            } else if (right && !lastRight && !left) {
                nextStep = Math.min(POSITION_STEPS, step + 1);
            }
            lastLeft = left;
            lastRight = right;
            double position = (double) nextStep / POSITION_STEPS;
            if (nextStep != step) {
                step = nextStep;
                servo.setPosition(position);
            }

            telemetry.addData("Servo command", "%.2f (%.0f us)", position,
                    PollenTrackingTurret.commandedPulseMicros(position));
            telemetry.addData("Modeled turret angle", "%.1f deg",
                    (PollenTrackingTurret.HOME - position) * PollenTrackingTurret.DEGREES_PER_SERVO_UNIT);
            telemetry.update();
            idle();
        }
    }
}
