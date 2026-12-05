package org.firstinspires.ftc.teamcode.localization;

import java.util.Random;

/** Run with javac/java on the desktop. The plant integrates pod travel during fixed-center turns. */
public final class PinpointTurnFitChecks {
    public static void main(String[] args) {
        Random random = new Random(55072);
        double maxCorrectionError = 0;
        int cases = 1000;
        for (int i = 0; i < cases; i++) {
            double actualXError = 36 * random.nextDouble() - 18;
            double actualYError = 36 * random.nextDouble() - 18;
            PinpointTurnFit fit = replay(random, actualXError, actualYError, false);
            PinpointTurnFit.Result result = fit.result();
            double error = Math.hypot(result.xPodCorrection - actualXError, result.yPodCorrection - actualYError);
            maxCorrectionError = Math.max(error, maxCorrectionError);
            if (error > .75 || result.worstHeldOut > 2) throw new AssertionError("Incorrect pod fit");
        }
        PinpointTurnFit.Result moved = replay(random, 0, 0, true).result();
        if (!(moved.heldOutRms > moved.rawRms)) throw new AssertionError("Inconsistent turns must fail cross-check");
        PinpointTurnFit oneWay = new PinpointTurnFit();
        for (int i = 0; i < 4; i++) oneWay.add(0, 0, 0, 0, 0, Math.PI / 2);
        if (oneWay.result() != null || oneWay.add(0, 0, 0, 0, 0, Math.PI)
                || oneWay.add(0, 0, 0, 0, 0, 0)) throw new AssertionError("Insufficient turning evidence");
        System.out.printf("%d seeded offset fits passed; worst recovery error %.3f mm. "
                + "Translation fixture rejected (%.2f mm raw, %.2f mm held out).%n",
                cases, maxCorrectionError, moved.rawRms, moved.heldOutRms);
    }

    private static PinpointTurnFit replay(Random rng, double actualXError, double actualYError, boolean move) {
        PinpointTurnFit fit = new PinpointTurnFit();
        for (int n = 0; n < 8; n++) {
            double h0 = 2 * Math.PI * rng.nextDouble() - Math.PI;
            double angle = Math.toRadians(55 + 105 * rng.nextDouble()) * (n % 2 == 0 ? 1 : -1);
            double step = angle / 256;
            double dx = 0, dy = 0;
            for (int i = 0; i < 256; i++) {
                double heading = h0 + (i + .5) * step;
                // Extra encoder travel from the actual pod positions after nominal compensation.
                double forward = -actualXError * step;
                double left = actualYError * step;
                dx += forward * Math.cos(heading) - left * Math.sin(heading);
                dy += forward * Math.sin(heading) + left * Math.cos(heading);
            }
            dx += rng.nextDouble() - .5;
            dy += rng.nextDouble() - .5;
            if (move && n == 7) dx += 30;
            double h1 = Math.IEEEremainder(h0 + angle, 2 * Math.PI);
            if (!fit.add(800, -400, h0, 800 + dx, -400 + dy, h1)) throw new AssertionError("Rejected a valid turn");
        }
        return fit;
    }
}
