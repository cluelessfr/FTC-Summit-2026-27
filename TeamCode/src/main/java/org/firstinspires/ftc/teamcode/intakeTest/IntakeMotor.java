package org.firstinspires.ftc.teamcode.intakeTest;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Shared intake test controls; update once per loop without blocking the drivetrain. */
public class IntakeMotor {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;
    private final VoltageSensor hubVoltage;
    private boolean running = false;

    private int direction = 1;
    private boolean lastMotor = false;
    private boolean lastDirection = false;

    public IntakeMotor(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        hubVoltage = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
    }

    public void update(Gamepad gamepad) {
        if (gamepad.cross && !lastMotor) {
            running = !running;
        }
        lastMotor = gamepad.cross;

        boolean reversePressed = gamepad.right_trigger >= TRIGGER_THRESHOLD;
        if (reversePressed && !lastDirection) {
            direction = -direction;
        }
        lastDirection = reversePressed;
        applyPower();
    }

    public double getForwardTransferCurrentAmps() {
        return isRunningForward() ? transferMotor.getCurrent(CurrentUnit.AMPS) : Double.NaN;
    }

    boolean isRunningForward() {
        return running && direction > 0;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake & Transfer", running ? "ON" : "OFF");
        telemetry.addData("Transfer current draw", "%.2f A", transferMotor.getCurrent(CurrentUnit.AMPS));
        if (hubVoltage != null) telemetry.addData("Hub supply", "%.2f V", hubVoltage.getVoltage());
        telemetry.addData("Intake current draw", "%.2f A", intakeMotor.getCurrent(CurrentUnit.AMPS));
    }

    public void start() {
        running = true;
        applyPower();
    }

    public void runForward() {
        direction = 1;
        start();
    }

    public void runReverse() {
        direction = -1;
        start();
    }

    public void stop() {
        running = false;
        applyPower();
    }

    private void applyPower() {
        double power = running ? direction : 0.0;
        intakeMotor.setPower(power);
        transferMotor.setPower(power);
    }
}
