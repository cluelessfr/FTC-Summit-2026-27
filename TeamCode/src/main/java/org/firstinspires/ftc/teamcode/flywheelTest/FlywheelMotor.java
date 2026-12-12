package org.firstinspires.ftc.teamcode.flywheelTest;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlywheelMotor {
    private static final double DEFAULT_TICKS_PER_REV = 28.0;

    // Target RPMs reduced by 100 RPM overall for 4-ball and 1-ball shots
    public static final double TARGET_RPM_4_BALL = 2300.0;
    public static final double TARGET_RPM_1_BALL = 2300.0;
    public static final double DEFAULT_TARGET_RPM = 2300.0;

    private final DcMotorEx flywheelMotor;
    private double ticksPerRev;
    private double targetRpm = DEFAULT_TARGET_RPM;
    private boolean flywheelRunning = false;
    private boolean lastPress = false;

    public FlywheelMotor(HardwareMap hardwareMap) {
        this(hardwareMap, DEFAULT_TICKS_PER_REV);
    }

    public FlywheelMotor(HardwareMap hardwareMap, double ticksPerRev) {
        this.ticksPerRev = ticksPerRev;
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheelMotor");
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setPower(0.0);
    }

    public void update(Gamepad gamepad) {
        if (gamepad.triangle && !lastPress) {
            flywheelRunning = !flywheelRunning;
        }
        lastPress = gamepad.triangle;

        if (flywheelRunning) {
            spinUp(targetRpm);
        } else {
            stop();
        }
    }

    public void setTicksPerRev(double ticksPerRev) {
        this.ticksPerRev = ticksPerRev;
    }

    public void setTargetRPM(double rpm) {
        this.targetRpm = rpm;
        if (flywheelRunning) {
            spinUp(targetRpm);
        }
    }

    public double getTargetRPM() {
        return targetRpm;
    }

    public double getCurrentRPM() {
        if (flywheelMotor == null) return 0.0;
        return (flywheelMotor.getVelocity() * 60.0) / ticksPerRev;
    }

    public boolean isReadyToFeed() {
        if (!flywheelRunning) return false;
        if (targetRpm > 0 && flywheelMotor != null && flywheelMotor.getMode() == DcMotor.RunMode.RUN_USING_ENCODER) {
            double currentRpm = getCurrentRPM();
            return Math.abs(currentRpm - targetRpm) <= 150.0;
        }
        return flywheelRunning;
    }

    public void spinUp() {
        spinUp(targetRpm);
    }

    public void spinUp4Ball() {
        spinUp(TARGET_RPM_4_BALL);
    }

    public void spinUp1Ball() {
        spinUp(TARGET_RPM_1_BALL);
    }

    public void spinUp(double rpm) {
        this.targetRpm = rpm;
        this.flywheelRunning = true;
        if (flywheelMotor != null) {
            flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            double ticksPerSec = targetRpm * (ticksPerRev / 60.0);
            flywheelMotor.setVelocity(ticksPerSec);
        }
    }

    public void stop() {
        flywheelRunning = false;
        if (flywheelMotor != null) {
            flywheelMotor.setPower(0.0);
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("Flywheel: Triangle toggles on/off");
        telemetry.addData("Flywheel status", flywheelRunning ? "RUNNING" : "STOPPED");
        telemetry.addData("Target RPM", "%.0f", targetRpm);
        telemetry.addData("Current RPM", "%.0f", getCurrentRPM());
        if (flywheelMotor != null) {
            telemetry.addData("Flywheel power", "%.0f%%", flywheelMotor.getPower() * 100.0);
        }
    }
}
