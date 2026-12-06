package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.intakeTest.FlowerMech;

@Disabled
@TeleOp(name = "Flower Mech ONLY", group = "Test")
public class FlowerMechTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        FlowerMech flowerMech = new FlowerMech(hardwareMap);

        try {
            telemetry.addLine("Tap GP1 D-pad left to retract or right to extend for 2.5 seconds.");
            flowerMech.addTelemetry(telemetry);
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                boolean retract = gamepad1.dpadLeftWasPressed();
                boolean extend = gamepad1.dpadRightWasPressed();
                if (retract && !extend) {
                    flowerMech.in();
                } else if (extend && !retract) {
                    flowerMech.out();
                }
                flowerMech.update();
                flowerMech.addTelemetry(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            flowerMech.stop();
        }
    }
}
