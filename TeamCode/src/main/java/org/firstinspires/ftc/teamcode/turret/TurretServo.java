package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

/** Initializes a positional turret servo and converts between angles and commands. */
public final class TurretServo {
    public static final String POLLEN_SERVO_MODEL = "goBILDA 25-4 Super Speed (2000-0025-0004)";
    // Standard 300-degree Super Speed in default positional mode.
    private static final double POLLEN_HOME_PULSE_US = 1500;
    private static final double POLLEN_SHAFT_DEGREES_PER_US = 0.15;
    private static final double POLLEN_GEAR_RATIO = 5.4 / 3.5;
    private static final double POLLEN_TRAVEL_LIMIT_DEGREES = 200;
    // Keep the established pulse limits independent of the installed angle calibration.
    private static final double POLLEN_PWM_HALF_SPAN_US = Math.floor(POLLEN_TRAVEL_LIMIT_DEGREES
            / (POLLEN_SHAFT_DEGREES_PER_US * POLLEN_GEAR_RATIO));
    // Update these from measured launcher angles versus pulse width.
    private static final double POLLEN_FORWARD_PULSE_US = POLLEN_HOME_PULSE_US;
    private static final double POLLEN_TURRET_DEGREES_PER_US = POLLEN_SHAFT_DEGREES_PER_US * POLLEN_GEAR_RATIO;
    public static final Calibration POLLEN = pollenCalibration(POLLEN_FORWARD_PULSE_US, POLLEN_TURRET_DEGREES_PER_US);
    private final Servo servo;
    private final Calibration calibration;

    public TurretServo(HardwareMap hardwareMap, Calibration calibration) {
        this.calibration = calibration;
        ServoImplEx configuredServo = hardwareMap.get(ServoImplEx.class, calibration.hardwareName);
        configuredServo.setPwmRange(calibration.pwmRange);
        configuredServo.setDirection(calibration.direction);
        configuredServo.setPosition(calibration.commandPositionForAngle(0));
        servo = configuredServo;
    }

    double setAngleDegrees(double turretDegrees) {
        double position = calibration.commandPositionForAngle(turretDegrees);
        if (position != servo.getPosition()) {
            setPosition(position);
        }
        return calibration.angleForPulseMicros(calibration.commandedPulseMicros(position));
    }

    public void setPosition(double position) {
        servo.setPosition(position);
    }

    static Calibration pollenCalibration(double forwardPulseUs, double turretDegreesPerUs) {
        PwmRange pwmRange = new PwmRange(POLLEN_HOME_PULSE_US - POLLEN_PWM_HALF_SPAN_US,
                POLLEN_HOME_PULSE_US + POLLEN_PWM_HALF_SPAN_US, 20_000);
        double pulseSpan = pwmRange.usPulseUpper - pwmRange.usPulseLower;
        Calibration calibration = new Calibration("pollenTurret", Servo.Direction.FORWARD, pwmRange,
                (forwardPulseUs - pwmRange.usPulseLower) / pulseSpan, turretDegreesPerUs * pulseSpan,
                POLLEN_GEAR_RATIO);
        if (!Double.isFinite(turretDegreesPerUs) || !(calibration.symmetricTravelDegrees() > 180)) {
            throw new IllegalArgumentException("POLLEN angle calibration must leave travel past 180 degrees in both directions");
        }
        return calibration;
    }

    public static final class Calibration {
        final String hardwareName;
        final Servo.Direction direction;
        final PwmRange pwmRange;
        private final double home;
        final double gearRatio; // Turret output degrees per servo input degree.
        private final double degreesPerServoUnit;

        private Calibration(String hardwareName, Servo.Direction direction, PwmRange pwmRange,
                            double home, double degreesPerServoUnit, double gearRatio) {
            this.hardwareName = hardwareName;
            this.direction = direction;
            this.pwmRange = pwmRange;
            this.home = home;
            this.gearRatio = gearRatio;
            this.degreesPerServoUnit = degreesPerServoUnit;
        }

        double positionForAngle(double turretDegrees) {
            return Math.max(0.0, Math.min(1.0, home - turretDegrees / degreesPerServoUnit));
        }

        double commandPositionForAngle(double turretDegrees) {
            double ideal = positionForAngle(turretDegrees);
            int pulse = (int) Math.round(pulseMicrosForPosition(ideal));
            return positionForPulseMicros(pulse);
        }

        public double homePosition() {
            return home;
        }

        public double angleForPosition(double position) {
            return (home - position) * degreesPerServoUnit;
        }

        double symmetricTravelDegrees() {
            return Math.min(POLLEN_TRAVEL_LIMIT_DEGREES,
                    Math.min(angleForPosition(0), -angleForPosition(1)));
        }

        public double pulseMicrosForPosition(double position) {
            double fraction = direction == Servo.Direction.FORWARD ? position : 1.0 - position;
            return Range.scale(fraction, 0, 1, pwmRange.usPulseLower, pwmRange.usPulseUpper);
        }

        public int commandedPulseMicros(double position) {
            // Lynx converts the scaled command to an integer before sending it to the Hub.
            return (int) pulseMicrosForPosition(position);
        }

        public double positionForPulseMicros(int pulse) {
            // Target the middle of the integer pulse bin so rounding in Range.scale cannot drop it by 1 us.
            double interior = Math.max(pwmRange.usPulseLower, Math.min(pwmRange.usPulseUpper, pulse + 0.5));
            double fraction = Range.scale(interior, pwmRange.usPulseLower, pwmRange.usPulseUpper, 0, 1);
            return direction == Servo.Direction.FORWARD ? fraction : 1.0 - fraction;
        }

        public double angleForPulseMicros(int pulse) {
            double fraction = Range.scale(pulse, pwmRange.usPulseLower, pwmRange.usPulseUpper, 0, 1);
            return angleForPosition(direction == Servo.Direction.FORWARD ? fraction : 1.0 - fraction);
        }
    }
}
