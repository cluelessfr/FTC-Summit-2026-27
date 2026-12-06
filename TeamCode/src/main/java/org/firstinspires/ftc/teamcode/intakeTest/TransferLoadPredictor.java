package org.firstinspires.ftc.teamcode.intakeTest;

import java.util.concurrent.TimeUnit;

/** Combines settled transfer load with evidence that a ball passed from intake to transfer. */
public final class TransferLoadPredictor {
    static final long SAMPLE_INTERVAL = TimeUnit.MILLISECONDS.toNanos(50);
    private static final long MAX_SAMPLE_GAP = TimeUnit.MILLISECONDS.toNanos(350);
    private static final long CONFIRM_TIME = TimeUnit.MILLISECONDS.toNanos(150);
    private static final long BASELINE_TIME = TimeUnit.MILLISECONDS.toNanos(450);
    private static final long MAX_INTAKE_PULSE = TimeUnit.MILLISECONDS.toNanos(650);
    private static final long HANDOFF_WINDOW = TimeUnit.MILLISECONDS.toNanos(800);

    // Trial thresholds. Steady footage supports the transfer bands, but misses the handoffs.
    private static final double INTAKE_RISE_AMPS = 0.35;
    private static final double INTAKE_RELEASE_AMPS = 0.18;
    private static final double TRANSFER_RISE_AMPS = 0.28;
    private static final double VOLTAGE_DROP = 0.045;

    private enum Handoff { IDLE, INTAKE_LOADED, WAITING_FOR_TRANSFER, BLOCKED }

    private int count = -1;
    private int pendingCount = -1;
    private long pendingSince;
    private long lastSample;
    private boolean haveSample;
    private double filteredTransfer;

    private Handoff handoff = Handoff.IDLE;
    private long phaseStarted;
    private boolean intakePulseRepeated;
    private double intakeBaseline = Double.NaN;
    private long intakeBaselineSince;
    private double quietVoltage = Double.NaN;
    private double transferBeforePulse;
    private double voltageBeforePulse = Double.NaN;
    private boolean confirmingHandoff;
    private long handoffEvidenceSince;

    /** Pass NaN for Hub voltage while other mechanisms are drawing power. */
    public int update(long now, double intakeAmps, double transferAmps, double volts) {
        if (!validCurrent(transferAmps)) {
            reset();
            return -1;
        }
        if (!validCurrent(intakeAmps)) clearIntakeHistory();
        if (!Double.isFinite(volts) || volts <= 0.0) {
            volts = Double.NaN;
            quietVoltage = Double.NaN;
            if (Double.isFinite(voltageBeforePulse)) confirmingHandoff = false;
            voltageBeforePulse = Double.NaN;
        }

        long elapsed = now - lastSample;
        if (haveSample && elapsed >= 0 && elapsed < SAMPLE_INTERVAL) return count;
        if (!haveSample || elapsed < 0 || elapsed > MAX_SAMPLE_GAP) {
            reset();
            filteredTransfer = transferAmps;
        }
        double previousTransfer = filteredTransfer;
        filteredTransfer += 0.35 * (transferAmps - filteredTransfer);
        lastSample = now;
        haveSample = true;

        if (validCurrent(intakeAmps) && updateHandoff(now, intakeAmps, previousTransfer, volts)) {
            acceptCount(count + 1);
            return count;
        }

        int candidate = currentCandidate();
        if (candidate > count && count >= 0
                && (handoff == Handoff.INTAKE_LOADED || handoff == Handoff.BLOCKED)) {
            candidate = count;
        }
        if (candidate == count) {
            pendingCount = -1;
        } else if (candidate != pendingCount) {
            pendingCount = candidate;
            pendingSince = now;
        } else if (now - pendingSince >= CONFIRM_TIME) {
            acceptCount(candidate);
        }
        return count;
    }

    private int currentCandidate() {
        int rawCount = TransferLoad.estimateBallCount(filteredTransfer);
        if (count < 0) return rawCount;
        if (count == 0) return filteredTransfer >= 2.94 ? 1 : 0;
        if (count == 1) {
            if (filteredTransfer < 2.74) return 0;
            return filteredTransfer >= 4.05 ? 2 : 1;
        }
        if (filteredTransfer < 3.75) return rawCount;
        if (count > 2 && filteredTransfer < 4.40) return 2;
        // Known-load footage overlaps at two through four balls. Keep the prior count here.
        return count;
    }

    private boolean updateHandoff(long now, double amps, double previousTransfer, double volts) {
        switch (handoff) {
            case IDLE:
                if (!Double.isFinite(intakeBaseline)) {
                    intakeBaseline = amps;
                    intakeBaselineSince = now;
                }
                if (count >= 0 && count < 4 && now - intakeBaselineSince >= BASELINE_TIME
                        && amps - intakeBaseline >= INTAKE_RISE_AMPS) {
                    handoff = Handoff.INTAKE_LOADED;
                    phaseStarted = now;
                    intakePulseRepeated = false;
                    transferBeforePulse = previousTransfer;
                    voltageBeforePulse = quietVoltage;
                } else {
                    intakeBaseline += 0.12 * (amps - intakeBaseline);
                    quietVoltage = Double.isFinite(quietVoltage)
                            ? quietVoltage + 0.12 * (volts - quietVoltage) : volts;
                }
                return false;
            case INTAKE_LOADED:
                long pulseTime = now - phaseStarted;
                if (pulseTime > MAX_INTAKE_PULSE) {
                    handoff = Handoff.BLOCKED;
                } else if (amps - intakeBaseline <= INTAKE_RELEASE_AMPS) {
                    handoff = intakePulseRepeated ? Handoff.WAITING_FOR_TRANSFER : Handoff.IDLE;
                    phaseStarted = now;
                } else {
                    intakePulseRepeated = true;
                }
                return false;
            case BLOCKED:
                if (amps - intakeBaseline <= INTAKE_RELEASE_AMPS) {
                    quietVoltage = volts;
                    handoff = Handoff.IDLE;
                }
                return false;
            case WAITING_FOR_TRANSFER:
                if (amps - intakeBaseline >= INTAKE_RISE_AMPS) {
                    handoff = Handoff.BLOCKED;
                    confirmingHandoff = false;
                    return false;
                }
                if (now - phaseStarted > HANDOFF_WINDOW) {
                    quietVoltage = volts;
                    handoff = Handoff.IDLE;
                    confirmingHandoff = false;
                    return false;
                }
                return confirmHandoff(now, amps - intakeBaseline <= INTAKE_RELEASE_AMPS ? volts : Double.NaN);
            default:
                throw new AssertionError(handoff);
        }
    }

    private boolean confirmHandoff(long now, double volts) {
        double minimumTransfer = count == 0 ? 2.74 : count == 1 ? 4.05 : 4.40;
        boolean plausibleLoad = filteredTransfer >= minimumTransfer && filteredTransfer <= 5.65;
        boolean transferRise = filteredTransfer - transferBeforePulse >= TRANSFER_RISE_AMPS;
        boolean voltageDrop = voltageBeforePulse - volts >= VOLTAGE_DROP;
        if (!plausibleLoad || (!transferRise && !voltageDrop)) {
            confirmingHandoff = false;
            return false;
        }
        if (!confirmingHandoff) {
            confirmingHandoff = true;
            handoffEvidenceSince = now;
        }
        return now - handoffEvidenceSince >= CONFIRM_TIME;
    }

    private void acceptCount(int estimate) {
        count = estimate;
        pendingCount = -1;
        handoff = Handoff.IDLE;
        confirmingHandoff = false;
        quietVoltage = Double.NaN;
        voltageBeforePulse = Double.NaN;
    }

    private static boolean validCurrent(double amps) {
        return Double.isFinite(amps) && amps >= 0.0;
    }

    private void clearIntakeHistory() {
        intakeBaseline = Double.NaN;
        quietVoltage = Double.NaN;
        voltageBeforePulse = Double.NaN;
        handoff = Handoff.IDLE;
        confirmingHandoff = false;
    }

    public void reset() {
        count = -1;
        pendingCount = -1;
        haveSample = false;
        clearIntakeHistory();
    }
}
