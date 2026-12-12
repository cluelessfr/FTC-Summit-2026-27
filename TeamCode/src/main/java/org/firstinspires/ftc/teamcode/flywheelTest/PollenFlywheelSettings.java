package org.firstinspires.ftc.teamcode.flywheelTest;

final class PollenFlywheelSettings {
    // Copy the tested Hub gains here and enable the override to use them on the robot.
    static final boolean USE_CUSTOM_PIDF = true;
    static final double P = 17, I = 3, D = 0, F = 0.1;

    // Each row is {actual flywheel RPM, horizontal distance in inches to the mapped CELL}.
    // Enter at least two rows. Both columns must increase from one row to the next.
    static final DistanceCurve MEASURED_SHOTS = new DistanceCurve(new double[][] {
    });

    // {flywheel RPM, horizontal distance to first floor contact in inches}
    static final DistanceCurve FLOOR_INFERRED_SHOTS = shotsFromFloorRanges(new double[][] {
        {2000, 93.5},
        {2100, 108.5},
        {2200, 119.5},
        {2300, 127.0},
        {2400, 135.0},
        {2500, 144.0}
    });

    private static DistanceCurve shotsFromFloorRanges(double[][] floorRanges) {
        double launchHeight = 10.0;
        double openingHeight = 1.457128 / 0.0254;
        double launchSlope = Math.tan(Math.toRadians(77.5));
        double[][] shots = new double[floorRanges.length][2];
        for (int i = 0; i < floorRanges.length; i++) {
            double range = floorRanges[i][1];
            // y(x) = launchHeight + launchSlope * x - curvature * x².
            // The floor touchdown fixes curvature. The larger root is the descending crossing.
            double curvature = (launchHeight + launchSlope * range) / (range * range);
            double discriminant = launchSlope * launchSlope - 4 * curvature * (openingHeight - launchHeight);
            double descendingRange = (launchSlope + Math.sqrt(discriminant)) / (2 * curvature);
            shots[i] = new double[]{floorRanges[i][0], descendingRange};
        }
        return new DistanceCurve(shots);
    }

    static final class DistanceCurve {
        private final double[][] points;

        DistanceCurve(double[][] measurements) {
            if (measurements.length == 1) {
                throw new IllegalArgumentException("Enter at least two measured flywheel points.");
            }
            points = new double[measurements.length][];
            double previousRpm = 0;
            double previousDistance = 0;
            for (int i = 0; i < measurements.length; i++) {
                double[] point = measurements[i];
                if (point.length != 2 || !Double.isFinite(point[0]) || !Double.isFinite(point[1])
                        || point[0] <= previousRpm || point[1] <= previousDistance
                        || point[0] > FlywheelMotor.MAX_SHOT_RPM) {
                    throw new IllegalArgumentException("Invalid flywheel calibration row " + (i + 1));
                }
                points[i] = point.clone();
                previousRpm = point[0];
                previousDistance = point[1];
            }
        }

        boolean isConfigured() {
            return points.length > 0;
        }

        double rpmAt(double distanceInches) {
            if (!Double.isFinite(distanceInches) || !isConfigured()
                    || distanceInches < points[0][1]) return Double.NaN;
            for (int i = 1; i < points.length; i++) {
                double[] upper = points[i];
                if (distanceInches <= upper[1]) {
                    double[] lower = points[i - 1];
                    double fraction = (distanceInches - lower[1]) / (upper[1] - lower[1]);
                    return lower[0] + fraction * (upper[0] - lower[0]);
                }
            }
            return Double.NaN;
        }
    }
}
