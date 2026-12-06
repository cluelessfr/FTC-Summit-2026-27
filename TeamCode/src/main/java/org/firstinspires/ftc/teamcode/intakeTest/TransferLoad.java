package org.firstinspires.ftc.teamcode.intakeTest;

/** Ball-load bands for the transfer motor while running forward. */
public final class TransferLoad {
    private TransferLoad() {}

    /** Estimate the ball count from forward transfer current, or -1 without a valid reading. */
    public static int estimateBallCount(double amps) {
        if (!Double.isFinite(amps) || amps < 0.0) return -1;
        // The recorded load ranges overlap. These cutoffs need a known-count robot check.
        if (amps < 2.42) return 0;
        if (amps < 3.9) return 1;
        if (amps < 4.95) return 2;
        if (amps < 5.05) return 3;
        return 4;
    }
}
