package org.firstinspires.ftc.teamcode.autoTest;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Disabled
@Autonomous(name = "Flower Autonomous Only", group = "Test")
public class FlowerAutonomousTest extends LinearOpMode {
    private static final long MOVE_MS = 2600;
    private static final long PAUSE_MS = 1000;

    @Override
    public void runOpMode() {
        CRServo flower = hardwareMap.get(CRServo.class, "flowerServo");
        flower.setPower(0.0);
        try {
            telemetry.addLine("START: out 2.6s, pause 1s, in 2.6s.");
            telemetry.addLine("Start with the flower mechanism in.");
            telemetry.update();
            waitForStart();
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive()) {
                double elapsed = timer.milliseconds();
                double power = elapsed < MOVE_MS ? -1.0
                        : elapsed < MOVE_MS + PAUSE_MS ? 0.0
                        : elapsed < 2 * MOVE_MS + PAUSE_MS ? 1.0 : 0.0;
                flower.setPower(power);
                telemetry.addData("Flower power", "%.1f", power);
                telemetry.addData("Elapsed", "%.1f s", elapsed / 1000.0);
                telemetry.update();
                idle();
            }
        } finally {
            flower.setPower(0.0);
        }
    }
}
