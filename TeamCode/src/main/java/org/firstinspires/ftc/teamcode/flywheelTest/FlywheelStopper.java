package org.firstinspires.ftc.teamcode.flywheelTest;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlywheelStopper {

    private static final double OPEN_POSITION = 0.64;
    private static final double CLOSED_POSITION = 0.78;
    private final Servo servo;
    private boolean open;
    private boolean lastCircle;

    public FlywheelStopper(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public FlywheelStopper(HardwareMap hardwareMap, boolean initiallyOpen) {
        servo = hardwareMap.get(Servo.class, "flywheelStopper");
        setOpen(initiallyOpen);
    }

    public void update(Gamepad gamepad) {
        if (gamepad.circle && !lastCircle) {
            setOpen(!open);
        }
        lastCircle = gamepad.circle;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flywheel stopper", "%s (%.2f)",
                open ? "OPEN" : "CLOSED", open ? OPEN_POSITION : CLOSED_POSITION);
    }

    public void stop() {
        setOpen(false);
    }

    private void setOpen(boolean open) {
        servo.setPosition(open ? OPEN_POSITION : CLOSED_POSITION);
        this.open = open;
    }
}
