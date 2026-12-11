package org.firstinspires.ftc.teamcode.flywheelTest;

final class PollenFlywheelSettings {
    // Copy the tested Hub gains here and enable the override to use them on the robot.
    static final boolean USE_CUSTOM_PIDF = true;
    static final double P = 17, I = 3, D = 0, F = 0.1;

    // Each row is {actual flywheel RPM, horizontal distance in inches to the mapped CELL}.
    // Enter at least two rows. Both columns must increase from one row to the next.
    static final DistanceCurve MEASURED_SHOTS = new DistanceCurve(new double[][] {
    });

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
