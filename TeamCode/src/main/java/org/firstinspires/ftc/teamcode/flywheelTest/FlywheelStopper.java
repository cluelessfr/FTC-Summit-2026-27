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

    public FlywheelStopper(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    public FlywheelStopper(HardwareMap hardwareMap, boolean initiallyOpen) {
        servo = hardwareMap.get(Servo.class, "flywheelStopper");
        setOpen(initiallyOpen);
    }

    public void update(Gamepad gamepad) {
        setOpen(gamepad.circle);
    }

    public void update(Gamepad gamepad, boolean readyToFeed) {
        setOpen(gamepad.circle && readyToFeed);
    }

    public boolean isOpen() {
        return open;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flywheel stopper", "%s (%.2f)",
                open ? "OPEN" : "CLOSED", open ? OPEN_POSITION : CLOSED_POSITION);
    }

    public void stop() {
        close();
    }

    public void open() {
        setOpen(true);
    }

    public void close() {
        setOpen(false);
    }

    public void setOpen(boolean open) {
        servo.setPosition(open ? OPEN_POSITION : CLOSED_POSITION);
        this.open = open;
    }
}
