package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Disabled
@TeleOp(name = "Pinpoint Turn Calibration", group = "Test")
public class PinpointTurnCalibration extends LinearOpMode {
    private static final double MAX_CAPTURE_RATE_DEG_PER_SECOND = 3;

    @Override
    public void runOpMode() {
        InitializePinpoint pinpoint = InitializePinpoint.forTurnCalibration(hardwareMap);
        PinpointTurnFit fit = new PinpointTurnFit();
        Pose2D start = null;
        boolean previousA = false;
        boolean previousB = false;
        String status = "Capture the first heading with A.";

        telemetry.addLine("Hand-turn the robot about a marked chassis datum. No motors are driven.");
        telemetry.addLine("A records the start and B records the stop. Turn 45–170 deg per trial.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPose();
            double rate = pinpoint.getHeadingVelocityDegreesPerSecond();
            boolean captureStart = gamepad1.a && !previousA;
            boolean captureEnd = gamepad1.b && !previousB;
            previousA = gamepad1.a;
            previousB = gamepad1.b;
            if (captureStart || captureEnd) {
                if (pose == null || !(Math.abs(rate) <= MAX_CAPTURE_RATE_DEG_PER_SECOND)) {
                    status = "Wait for Pinpoint READY and the chassis to stop.";
                } else if (captureStart) {
                    start = pose;
                    status = "Turn about the same mark, stop, then press B.";
                } else if (start == null) {
                    status = "Press A before the turn.";
                } else if (recordTurn(fit, start, pose)) {
                    start = null;
                    status = "Saved. Press A to begin another trial.";
                } else {
                    status = "Use a 45–170 deg turn. Press A to restart the trial.";
                }
            }

            telemetry.addData("Capture", status);
            telemetry.addData("Saved turns", fit.count());
            telemetry.addData("Current pod offsets X / Y (mm)", "%.2f / %.2f",
                    pinpoint.getXPodOffset(), pinpoint.getYPodOffset());
            PinpointTurnFit.Result result = fit.result();
            if (result == null) {
                telemetry.addLine("Collect at least two turns in each direction.");
            } else {
                telemetry.addData("Drift before / cross-check RMS (mm)", "%.1f / %.1f", result.rawRms, result.heldOutRms);
                telemetry.addData("Worst cross-check (mm)", "%.1f", result.worstHeldOut);
                if (result.heldOutRms < result.rawRms) {
                    telemetry.addData("Candidate pod offsets X / Y (mm)", "%.2f / %.2f",
                            pinpoint.getXPodOffset() + result.xPodCorrection,
                            pinpoint.getYPodOffset() + result.yPodCorrection);
                } else {
                    telemetry.addLine("The offset fit did not reduce drift on held-out turns.");
                }
            }
            pinpoint.addTelemetry(telemetry);
            telemetry.update();
            idle();
        }
    }

    private static boolean recordTurn(PinpointTurnFit fit, Pose2D start, Pose2D end) {
        double x0 = start.getX(DistanceUnit.MM), y0 = start.getY(DistanceUnit.MM);
        double x1 = end.getX(DistanceUnit.MM), y1 = end.getY(DistanceUnit.MM);
        double h0 = start.getHeading(AngleUnit.RADIANS), h1 = end.getHeading(AngleUnit.RADIANS);
        if (!fit.add(x0, y0, h0, x1, y1, h1)) return false;
        RobotLog.ii("PinpointTurnCalibration", "startMm=(%.2f,%.2f) headingDeg=%.2f endMm=(%.2f,%.2f) headingDeg=%.2f",
                x0, y0, Math.toDegrees(h0), x1, y1, Math.toDegrees(h1));
        return true;
    }
}
