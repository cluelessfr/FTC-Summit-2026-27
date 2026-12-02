package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelStopper;

@Disabled
@TeleOp(name = "Flywheel Stopper ONLY", group = "Test")
public class FlywheelStopperONLY extends LinearOpMode {
    @Override
    public void runOpMode() {
        FlywheelStopper stopper = new FlywheelStopper(hardwareMap);
        try {
            telemetry.addLine("GP1 B/Circle switches between open and closed.");
            stopper.addTelemetry(telemetry);
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                stopper.update(gamepad1);
                stopper.addTelemetry(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            stopper.stop();
        }
    }
}
