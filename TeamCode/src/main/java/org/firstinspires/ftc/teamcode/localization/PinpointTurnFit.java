package org.firstinspires.ftc.teamcode.localization;

import java.util.ArrayList;
import java.util.List;

/** Fits a constant pod-offset error from marked-center turns. Distances are in millimeters. */
final class PinpointTurnFit {
    private final List<Turn> turns = new ArrayList<>();

    boolean add(double x0, double y0, double h0, double x1, double y1, double h1) {
        double change = Math.IEEEremainder(h1 - h0, 2 * Math.PI);
        if (!Double.isFinite(change) || !Double.isFinite(x0) || !Double.isFinite(y0)
                || !Double.isFinite(x1) || !Double.isFinite(y1)
                || Math.abs(change) < Math.toRadians(45) || Math.abs(change) > Math.toRadians(170)) return false;
        turns.add(new Turn(Math.cos(h1) - Math.cos(h0), Math.sin(h1) - Math.sin(h0),
                x1 - x0, y1 - y0, change > 0));
        return true;
    }

    int count() {
        return turns.size();
    }

    Result result() {
        double numeratorX = 0, numeratorY = 0, weight = 0, rawSquared = 0;
        int leftTurns = 0;
        for (Turn turn : turns) {
            numeratorX += turn.leftNumerator();
            numeratorY += turn.forwardNumerator();
            weight += turn.weight();
            rawSquared += turn.dx * turn.dx + turn.dy * turn.dy;
            if (turn.leftTurn) leftTurns++;
        }
        if (leftTurns < 2 || turns.size() - leftTurns < 2) return null;

        double worstHeldOut = 0, heldOutSquared = 0;
        for (Turn turn : turns) {
            double otherWeight = weight - turn.weight();
            double left = (numeratorX - turn.leftNumerator()) / otherWeight;
            double forward = (numeratorY - turn.forwardNumerator()) / otherWeight;
            double error = Math.hypot(turn.dx - (turn.c * forward - turn.s * left),
                    turn.dy - (turn.s * forward + turn.c * left));
            worstHeldOut = Math.max(worstHeldOut, error);
            heldOutSquared += error * error;
        }
        return new Result(numeratorX / weight, numeratorY / weight, Math.sqrt(rawSquared / turns.size()),
                Math.sqrt(heldOutSquared / turns.size()), worstHeldOut);
    }

    static final class Result {
        final double xPodCorrection, yPodCorrection, rawRms, heldOutRms, worstHeldOut;

        Result(double xPodCorrection, double yPodCorrection, double rawRms, double heldOutRms,
               double worstHeldOut) {
            this.xPodCorrection = xPodCorrection;
            this.yPodCorrection = yPodCorrection;
            this.rawRms = rawRms;
            this.heldOutRms = heldOutRms;
            this.worstHeldOut = worstHeldOut;
        }
    }

    private static final class Turn {
        final double c, s, dx, dy;
        final boolean leftTurn;

        Turn(double c, double s, double dx, double dy, boolean leftTurn) {
            this.c = c;
            this.s = s;
            this.dx = dx;
            this.dy = dy;
            this.leftTurn = leftTurn;
        }

        double weight() { return c * c + s * s; }
        double leftNumerator() { return -s * dx + c * dy; }
        double forwardNumerator() { return c * dx + s * dy; }
    }
}
