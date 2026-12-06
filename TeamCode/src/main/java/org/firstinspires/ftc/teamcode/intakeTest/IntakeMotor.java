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
    private LoadSample loadSample;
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

    public double getHubVoltage() {
        return hubVoltage == null ? Double.NaN : hubVoltage.getVoltage();
    }

    boolean isRunningForward() {
        return running && direction > 0;
    }

    public void addTelemetry(Telemetry telemetry) {
        addTelemetry(telemetry, getHubVoltage());
    }

    public void addTelemetry(Telemetry telemetry, double supplyVolts) {
        addTelemetry(telemetry, intakeMotor.getCurrent(CurrentUnit.AMPS),
                transferMotor.getCurrent(CurrentUnit.AMPS), supplyVolts);
    }

    public void addTelemetry(Telemetry telemetry, LoadSample sample) {
        addTelemetry(telemetry, sample.intakeAmps, sample.transferAmps, sample.supplyVolts);
    }

    private void addTelemetry(Telemetry telemetry, double intakeAmps, double transferAmps,
                              double supplyVolts) {
        telemetry.addData("Intake & Transfer", running ? "ON" : "OFF");
        telemetry.addData("Transfer current draw", "%.2f A", transferAmps);
        if (Double.isFinite(supplyVolts)) telemetry.addData("Hub supply", "%.2f V", supplyVolts);
        telemetry.addData("Intake current draw", "%.2f A", intakeAmps);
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

    /** Shares the same nearby readings between prediction and telemetry. */
    public LoadSample sampleLoad() {
        long now = System.nanoTime();
        boolean forward = isRunningForward();
        if (loadSample == null || forward != loadSample.forward
                || now - loadSample.timeNanos >= TransferLoadPredictor.SAMPLE_INTERVAL) {
            loadSample = new LoadSample(now, forward, intakeMotor.getCurrent(CurrentUnit.AMPS),
                    transferMotor.getCurrent(CurrentUnit.AMPS), getHubVoltage());
        }
        return loadSample;
    }

    public static final class LoadSample {
        public final long timeNanos;
        public final boolean forward;
        public final double intakeAmps;
        public final double transferAmps;
        public final double supplyVolts;

        private LoadSample(long timeNanos, boolean forward, double intakeAmps, double transferAmps,
                           double supplyVolts) {
            this.timeNanos = timeNanos;
            this.forward = forward;
            this.intakeAmps = intakeAmps;
            this.transferAmps = transferAmps;
            this.supplyVolts = supplyVolts;
        }
    }

    private void applyPower() {
        double power = running ? direction : 0.0;
        intakeMotor.setPower(power);
        transferMotor.setPower(power);
    }
}
