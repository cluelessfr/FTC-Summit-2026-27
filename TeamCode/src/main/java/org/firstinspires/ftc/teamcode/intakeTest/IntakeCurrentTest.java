package org.firstinspires.ftc.teamcode.intakeTest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Intake Current Test", group = "Test")
public class IntakeCurrentTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        IntakeMotor intake = new IntakeMotor(hardwareMap);
        try {
            telemetry.addLine("A/Cross toggles intake and transfer. Right trigger switches direction.");
            telemetry.addLine("Ball load is estimated while the transfer runs forward.");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                intake.update(gamepad1);
                double transferAmps = intake.getForwardTransferCurrentAmps();
                int ballCount = TransferLoad.estimateBallCount(transferAmps);
                if (Double.isFinite(transferAmps)) {
                    telemetry.addData("Forward transfer current", "%.2f A", transferAmps);
                } else {
                    telemetry.addData("Forward transfer current", "Unavailable");
                }
                telemetry.addData("Estimated balls in transfer",
                        ballCount < 0 ? "Unavailable" : Integer.toString(ballCount));
                telemetry.update();
                idle();
            }
        } finally {
            intake.stop();
        }
    }
}
