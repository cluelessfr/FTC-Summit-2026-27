package org.firstinspires.ftc.teamcode.intakeTest;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlowerMech {
    private static final double RUN_POWER = 0.5;
    private static final int TRAVEL_TIME_MS = 2500;

    private final CRServo flowerServo;
    private final ElapsedTime holdTimer = new ElapsedTime();
    private int direction;
    private double lastHoldMs;
    private boolean timedRun;

    public FlowerMech(HardwareMap hardwareMap) {
        flowerServo = hardwareMap.get(CRServo.class, "flowerServo");
        flowerServo.setPower(0.0);
    }

    public void out() {
        startTimedRun(1);
    }

    public void in() {
        startTimedRun(-1);
    }

    /** Call once per OpMode loop to stop a timed move when it finishes. */
    public void update() {
        if (timedRun && holdTimer.milliseconds() >= TRAVEL_TIME_MS) {
            stop();
        }
    }

    public void update(Gamepad gamepad) {
        boolean left = gamepad.dpad_left;
        boolean right = gamepad.dpad_right;
        if (timedRun && !left && !right) {
            update();
        } else if (left == right) {
            stop();
        } else {
            timedRun = false;
            setDirection(left ? -1 : 1);
        }
    }

    public void stop() {
        timedRun = false;
        setDirection(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flower servo power", "%.2f", direction * RUN_POWER);
        telemetry.addData("Current run time", "%.0f ms",
                direction == 0 ? 0.0 : holdTimer.milliseconds());
        telemetry.addData("Last run time", "%.0f ms", lastHoldMs);
    }

    private void startTimedRun(int nextDirection) {
        if (direction == nextDirection) {
            if (timedRun) return;
            holdTimer.reset();
        } else {
            setDirection(nextDirection);
        }
        timedRun = true;
    }

    private void setDirection(int nextDirection) {
        if (direction == nextDirection) return;

        flowerServo.setPower(nextDirection * RUN_POWER);
        if (direction != 0) {
            lastHoldMs = holdTimer.milliseconds();
        }
        holdTimer.reset();
        direction = nextDirection;
    }
}
