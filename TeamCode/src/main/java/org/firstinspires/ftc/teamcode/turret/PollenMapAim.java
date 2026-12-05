package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.turret.PollenTurret.Vector;

/** Centers the projected launcher width in the mapped raised CELL aperture. */
final class PollenMapAim {
    // Symmetric envelope about the CAD turret axis, rounded out to cover both launcher walls.
    private static final double LAUNCHER_HALF_WIDTH_METERS = 0.0485;
    private static final double BALL_RADIUS_METERS = 0.03556;
    static final double LAUNCH_HEIGHT_METERS = 0.254; // Reported ball-center exit height, about 10 in.
    private static final double HOOD_RADIANS = Math.toRadians(77.5);
    private static final double HOOD_COS = Math.cos(HOOD_RADIANS);
    private static final double HOOD_SIN = Math.sin(HOOD_RADIANS);
    private static final double HOOD_TAN = Math.tan(HOOD_RADIANS);
    private static final double GRAVITY = 9.80665;

    // Field CAD. Height along the sloping rim plane is measured from the projected map point.
    private static final double RIM_TILT_COS = Math.sqrt(0.75);
    private static final double RIM_HALF_WIDTH_METERS = 0.254693;
    private static final double RIM_FLOOR_METERS = -0.144181;
    private static final double RIM_PEAK_METERS = 0.217675;
    private static final double ROOF_NORMAL_X = 0.538389;
    private static final double ROOF_NORMAL_HEIGHT = Math.sqrt(1 - ROOF_NORMAL_X * ROOF_NORMAL_X);
    private static final double MAP_INSET_METERS = 0.0508;

    private static final double APPROACH_FADE_START_METERS = 0.2032;
    private static final double APPROACH_FADE_SPAN_METERS = 0.2032;
    private static final double DESCENT_FADE_SPAN_METERS = 0.1016;
    private static final double CLEARANCE_SOFTENING_METERS = 0.0127;
    private static final double SCORE_BLEND = 0.003;
    private static final int SEARCH_STEPS_EITHER_SIDE = 6;
    private static final double SEARCH_STEP_DEGREES = 0.20;
    private static final double YAW_SAMPLE_DEGREES = 0.5;
    private static final double[] SPEED_SCALES = {0.96, 0.98, 1, 1.02, 1.04};

    private PollenMapAim() { }

    static Vector withLauncherClearance(boolean blue, boolean audience, Vector pivot,
                                        Vector opening, Vector regionalAim) {
        // Mirror into the Blue Audience geometry. Local positive Y goes into the CELL.
        double xSign = blue ? 1 : -1;
        double ySign = audience ? 1 : -1;
        double pivotX = (pivot.x - opening.x) * xSign;
        double pivotY = (pivot.y - opening.y) * ySign;
        double approachWeight = Math.min(1, (-pivotY - APPROACH_FADE_START_METERS) / APPROACH_FADE_SPAN_METERS);
        double height = LAUNCH_HEIGHT_METERS - opening.z;
        double range = Math.hypot(pivotX, pivotY);
        // The ideal shot reaches the mapped point at its apex at this range.
        double apexRange = -2 * height / HOOD_TAN;
        double descentWeight = Math.min(1, (range - apexRange) / DESCENT_FADE_SPAN_METERS);
        double correctionWeight = Math.min(approachWeight, descentWeight);
        if (correctionWeight <= 0) return regionalAim;

        double flightTerm = range * HOOD_TAN + height;
        // Use ideal centerline exit speed to sample horizontal clearance independently of RPM calibration.
        double speed = range * Math.sqrt(GRAVITY / (2 * HOOD_COS * HOOD_COS * flightTerm));
        double dx = (regionalAim.x - pivot.x) * xSign;
        double dy = (regionalAim.y - pivot.y) * ySign;
        double bearing = Math.atan2(dy, dx);
        double weightedTrim = 0;
        double weightSum = 0;
        for (int i = -SEARCH_STEPS_EITHER_SIDE; i <= SEARCH_STEPS_EITHER_SIDE; i++) {
            double trim = Math.toRadians(i * SEARCH_STEP_DEGREES);
            double score = clearanceScore(pivotX, pivotY, height, bearing + trim, speed);
            // Blend neighboring headings to avoid discrete goal jumps as the robot moves.
            double weight = Math.exp(score / SCORE_BLEND);
            weightedTrim += trim * weight;
            weightSum += weight;
        }
        double trim = correctionWeight * weightedTrim / weightSum;
        double cos = Math.cos(trim);
        double sin = Math.sin(trim);
        return new Vector(pivot.x + xSign * (dx * cos - dy * sin),
                pivot.y + ySign * (dx * sin + dy * cos), regionalAim.z);
    }

    private static double clearanceScore(double x, double y, double height, double bearing, double speed) {
        double score = 0;
        for (int yaw = -1; yaw <= 1; yaw++) {
            double angle = bearing + Math.toRadians(yaw * YAW_SAMPLE_DEGREES);
            double forwardX = Math.cos(angle);
            double forwardY = Math.sin(angle);
            double leftX = -forwardY * LAUNCHER_HALF_WIDTH_METERS;
            double leftY = forwardX * LAUNCHER_HALF_WIDTH_METERS;
            for (double scale : SPEED_SCALES) {
                double vx = forwardX * speed * scale * HOOD_COS;
                double vy = forwardY * speed * scale * HOOD_COS;
                double vz = speed * scale * HOOD_SIN;
                double center = rimClearance(x, y, height, vx, vy, vz) - BALL_RADIUS_METERS;
                double left = rimClearance(x + leftX, y + leftY, height, vx, vy, vz);
                double right = rimClearance(x - leftX, y - leftY, height, vx, vy, vz);
                double margin = Math.min(center, Math.min(left, right));
                score += margin / Math.sqrt(margin * margin + CLEARANCE_SOFTENING_METERS * CLEARANCE_SOFTENING_METERS);
            }
        }
        return score / (3 * SPEED_SCALES.length);
    }

    private static double rimClearance(double x, double y, double height, double vx, double vy, double vz) {
        // Solve for the crossing into the tilted rim plane, then measure inward from its five edges.
        double a = -0.25 * GRAVITY;
        double b = -RIM_TILT_COS * vy + 0.5 * vz;
        double c = -RIM_TILT_COS * y + 0.5 * height - MAP_INSET_METERS;
        double discriminant = b * b - 4 * a * c;
        if (discriminant <= 0) return -1;
        double time = (-b - Math.sqrt(discriminant)) / (2 * a);
        if (time <= 0 || time >= 3) return -1;
        double across = Math.abs(x + vx * time);
        double up = 0.5 * (y + vy * time) + RIM_TILT_COS * (height + vz * time - 0.5 * GRAVITY * time * time);
        double roof = ROOF_NORMAL_HEIGHT * (RIM_PEAK_METERS - up) - ROOF_NORMAL_X * across;
        return Math.min(RIM_HALF_WIDTH_METERS - across, Math.min(up - RIM_FLOOR_METERS, roof));
    }
}
