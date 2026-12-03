package org.firstinspires.ftc.teamcode.turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Initializes a positional turret servo and converts between angles and commands. */
public final class TurretServo {
    // goBILDA 2000-0025-0003 in default positional mode.
    private static final double POLLEN_HOME_PULSE_US = 1500;
    private static final double POLLEN_SHAFT_DEGREES_PER_US = 0.15;
    private static final double POLLEN_GEAR_RATIO = 5.4 / 3.5;
    private static final double POLLEN_TRAVEL_LIMIT_DEGREES = 200;
    // Round the pulse range inward to whole microseconds.
    private static final double POLLEN_PWM_HALF_SPAN_US = Math.floor(POLLEN_TRAVEL_LIMIT_DEGREES
            / (POLLEN_SHAFT_DEGREES_PER_US * POLLEN_GEAR_RATIO));
    public static final Calibration POLLEN = new Calibration("pollenTurret", Servo.Direction.FORWARD,
            new PwmRange(POLLEN_HOME_PULSE_US - POLLEN_PWM_HALF_SPAN_US,
                    POLLEN_HOME_PULSE_US + POLLEN_PWM_HALF_SPAN_US, 20_000),
            0.5, POLLEN_SHAFT_DEGREES_PER_US, POLLEN_GEAR_RATIO);
    private static final double POSITION_WRITE_THRESHOLD = 0.0001;

    private final Servo servo;
    private final Calibration calibration;

    public TurretServo(HardwareMap hardwareMap, Calibration calibration) {
        this.calibration = calibration;
        ServoImplEx configuredServo = hardwareMap.get(ServoImplEx.class, calibration.hardwareName);
        configuredServo.setPwmRange(calibration.pwmRange);
        configuredServo.setDirection(calibration.direction);
        configuredServo.setPosition(calibration.home);
        servo = configuredServo;
    }

    void setAngleDegrees(double turretDegrees) {
        double position = calibration.positionForAngle(turretDegrees);
        if (Math.abs(position - servo.getPosition()) >= POSITION_WRITE_THRESHOLD) {
            setPosition(position);
        }
    }

    public void setPosition(double position) {
        servo.setPosition(position);
    }

    public static final class Calibration {
        final String hardwareName;
        final Servo.Direction direction;
        final PwmRange pwmRange;
        private final double home;
        final double gearRatio; // Turret output degrees per servo input degree.
        private final double degreesPerServoUnit;

        Calibration(String hardwareName, Servo.Direction direction, PwmRange pwmRange,
                    double home, double shaftDegreesPerMicrosecond, double gearRatio) {
            this.hardwareName = hardwareName;
            this.direction = direction;
            this.pwmRange = pwmRange;
            this.home = home;
            this.gearRatio = gearRatio;
            degreesPerServoUnit = (pwmRange.usPulseUpper - pwmRange.usPulseLower)
                    * shaftDegreesPerMicrosecond * gearRatio;
        }

        double positionForAngle(double turretDegrees) {
            return Math.max(0.0, Math.min(1.0, home - turretDegrees / degreesPerServoUnit));
        }

        public double homePosition() {
            return home;
        }

        public double angleForPosition(double position) {
            return (home - position) * degreesPerServoUnit;
        }

        public double pulseMicrosForPosition(double position) {
            double fraction = direction == Servo.Direction.FORWARD ? position : 1.0 - position;
            return pwmRange.usPulseLower + fraction * (pwmRange.usPulseUpper - pwmRange.usPulseLower);
        }
    }
}
