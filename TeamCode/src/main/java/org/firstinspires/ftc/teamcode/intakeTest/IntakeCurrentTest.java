package org.firstinspires.ftc.teamcode.intakeTest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

@TeleOp(name = "Intake Current Test", group = "Test")
public class IntakeCurrentTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        IntakeMotor intake = new IntakeMotor(hardwareMap);
        TransferLoadPredictor loadPredictor = new TransferLoadPredictor();
        try {
            telemetry.addLine("A/Cross toggles intake and transfer. Right trigger switches direction.");
            telemetry.addLine("Ball load uses both motor currents, Hub voltage, and the previous count.");
            telemetry.update();
            waitForStart();

            IntakeMotor.LoadSample lastLogged = null;
            while (opModeIsActive()) {
                intake.update(gamepad1);
                IntakeMotor.LoadSample sample = intake.sampleLoad();
                int ballCount = loadPredictor.update(sample.timeNanos, sample.intakeAmps,
                        sample.forward ? sample.transferAmps : Double.NaN, sample.supplyVolts);
                if (sample.forward && sample != lastLogged) {
                    RobotLog.ii("TransferLoad", "t_ns=%d intake_a=%.3f transfer_a=%.3f hub_v=%.3f balls=%d",
                            sample.timeNanos, sample.intakeAmps, sample.transferAmps, sample.supplyVolts, ballCount);
                    lastLogged = sample;
                }
                intake.addTelemetry(telemetry, sample);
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
