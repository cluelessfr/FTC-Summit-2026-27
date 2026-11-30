package org.firstinspires.ftc.teamcode.flywheelTest;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlywheelMotor {
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final int POWER_STEP_PERCENT = 5;
    private final DcMotorEx flywheelMotor;
    private final boolean adjustablePower;
    private boolean flywheelRunning = false;
    private boolean lastPress = false;
    private boolean lastDecrease;
    private boolean lastIncrease;
    private int powerPercent = 100;

    public FlywheelMotor(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    public FlywheelMotor(HardwareMap hardwareMap, boolean adjustablePower) {
        this.adjustablePower = adjustablePower;
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheelMotor");
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setPower(0.0);
    }

    public void update(Gamepad gamepad) {
        boolean togglePressed = gamepad.left_trigger >= TRIGGER_THRESHOLD;
        if (togglePressed && !lastPress) {
            flywheelRunning = !flywheelRunning;
        }
        lastPress = togglePressed;

        if (adjustablePower) {
            boolean decrease = gamepad.dpad_left;
            boolean increase = gamepad.dpad_right;
            if (decrease && !increase && !lastDecrease) powerPercent = Math.max(0, powerPercent - POWER_STEP_PERCENT);
            if (increase && !decrease && !lastIncrease) powerPercent = Math.min(100, powerPercent + POWER_STEP_PERCENT);
            lastDecrease = decrease;
            lastIncrease = increase;
        }
        applyPower();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("Flywheel: left trigger toggles on/off.");
        if (adjustablePower) telemetry.addData("Flywheel selected power", "%d%%", powerPercent);
        telemetry.addData("Flywheel status", flywheelRunning ? "RUNNING" : "STOPPED");
        telemetry.addData("Flywheel commanded power", "%.0f%%", flywheelMotor.getPower() * 100.0);
    }

    public void start() {
        flywheelRunning = true;
        applyPower();
    }

    public void stop() {
        flywheelRunning = false;
        applyPower();
    }

    private void applyPower() {
        flywheelMotor.setPower(flywheelRunning ? powerPercent / 100.0 : 0.0);
    }
}
