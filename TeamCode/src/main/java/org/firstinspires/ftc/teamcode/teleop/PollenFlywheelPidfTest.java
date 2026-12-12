package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelStopper;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;

@TeleOp(name = "POLLEN Flywheel PIDF", group = "Test")
public class PollenFlywheelPidfTest extends LinearOpMode {
    private static final int LOW_RPM = 2000;
    private static final int HIGH_RPM = 2600;
    private static final String[] GAIN_NAMES = {"P", "I", "D", "F"};
    private static final double[] GAIN_STEPS = {1.0, 0.01, 0.01, 0.10};
    private static final double MAX_HUB_GAIN = Integer.MAX_VALUE / 65536.0;

    @Override
    public void runOpMode() {
        FlywheelMotor flywheel = FlywheelMotor.forEncoderRpm(hardwareMap);
        PIDFCoefficients original = flywheel.getVelocityPidf();
        PIDFCoefficients active = original;
        IntakeMotor intake = new IntakeMotor(hardwareMap);
        FlywheelStopper stopper = new FlywheelStopper(hardwareMap, false);
        int gain = 0;
        int targetRpm = LOW_RPM;
        boolean gainsChanged = false;

        try {
            telemetry.addLine("Use an empty transfer for the velocity step test.");
            telemetry.addData("Starting velocity PIDF", original);
            telemetry.addLine("Left trigger toggles flywheel. RB switches 2000 / 2600 RPM.");
            telemetry.addLine("A/Cross toggles intake and transfer. Hold right trigger to reverse both.");
            telemetry.addLine("For a loaded test, wait for READY TO FEED, then hold B/Circle to feed.");
            telemetry.addLine("While stopped, D-pad left/right selects a gain. Up/down edits it.");
            telemetry.addLine("Hold LB for 10x gain steps. X zeros P, I, D. Y restores starting gains.");
            flywheel.addInitializationTelemetry(telemetry);
            telemetry.update();
            waitForStart();

            long startNanos = System.nanoTime();
            RobotLog.ii("PollenFlywheel", "t_ms=0 gains=%s", original);
            while (opModeIsActive()) {
                if (gamepad1.rightBumperWasPressed()) {
                    targetRpm = targetRpm == LOW_RPM ? HIGH_RPM : LOW_RPM;
                }
                flywheel.updateForCalibration(gamepad1, targetRpm);
                if (!flywheel.isRunning()) {
                    if (gamepad1.dpadLeftWasPressed()) gain = (gain + 3) % GAIN_NAMES.length;
                    if (gamepad1.dpadRightWasPressed()) gain = (gain + 1) % GAIN_NAMES.length;
                    boolean increase = gamepad1.dpadUpWasPressed();
                    boolean decrease = gamepad1.dpadDownWasPressed();
                    PIDFCoefficients requested = null;
                    if (gamepad1.yWasPressed()) {
                        requested = original;
                    } else if (gamepad1.xWasPressed()) {
                        requested = new PIDFCoefficients(0, 0, 0, active.f);
                    } else if (increase != decrease) {
                        double[] values = {active.p, active.i, active.d, active.f};
                        double step = GAIN_STEPS[gain] * (gamepad1.left_bumper ? 10 : 1);
                        values[gain] = Math.max(0,
                                Math.min(MAX_HUB_GAIN, values[gain] + (increase ? step : -step)));
                        requested = new PIDFCoefficients(values[0], values[1], values[2], values[3]);
                    }
                    if (requested != null) {
                        gainsChanged = true;
                        flywheel.setVelocityPidf(requested);
                        active = flywheel.getVelocityPidf();
                        RobotLog.ii("PollenFlywheel", "t_ms=%.1f gains=%s",
                                (System.nanoTime() - startNanos) / 1e6, active);
                    }
                }

                stopper.update(gamepad1);
                intake.update(gamepad1);
                IntakeMotor.LoadSample sample = intake.sampleLoad();
                flywheel.logTuningSample(startNanos, sample.supplyVolts, stopper.isOpen());
                telemetry.addData("Selected gain", GAIN_NAMES[gain]);
                telemetry.addData("Applied velocity PIDF", "P %.4f / I %.4f / D %.4f / F %.4f",
                        active.p, active.i, active.d, active.f);
                telemetry.addData("Step target", "%d RPM", targetRpm);
                flywheel.addTelemetry(telemetry);
                intake.addTelemetry(telemetry, sample);
                stopper.addTelemetry(telemetry);
                telemetry.update();
                idle();
            }
        } finally {
            try {
                try {
                    stopper.stop();
                } finally {
                    intake.stop();
                }
            } finally {
                stopFlywheel(flywheel, original, gainsChanged);
            }
        }
    }

    private static void stopFlywheel(FlywheelMotor flywheel, PIDFCoefficients original, boolean gainsChanged) {
        try {
            flywheel.stop();
        } finally {
            if (gainsChanged) flywheel.setVelocityPidf(original);
        }
    }
}
