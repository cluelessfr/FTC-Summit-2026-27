package org.firstinspires.ftc.teamcode.intakeTest;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeServos {

    private final Servo SERVO_1;
    private boolean lastSquare = false;
    private boolean lastTriangle = false;
    private final double fullyBack = 0.63;
    private final double fullExtension = 0.21;
    private double nectarHeight = 0.34;
    private double pollenHeight = 0.31;

    public IntakeServos(HardwareMap hardwareMap) {
        String servo_1_name = "intakeServo";
        SERVO_1 = hardwareMap.get(Servo.class, servo_1_name);
        SERVO_1.setPosition(pollenHeight);
    }

    public void update(Gamepad gamepad) {
        if (gamepad.square && !lastSquare) {
            SERVO_1.setPosition(fullExtension);
        }
        lastSquare = gamepad.square;

        if (gamepad.triangle && !lastTriangle) {
            if (SERVO_1.getPosition() == pollenHeight) {
                SERVO_1.setPosition(nectarHeight);
            }
            else {
                SERVO_1.setPosition(pollenHeight);
            }
        }
        lastTriangle = gamepad.triangle;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Servo commands (0-1)", "%.2f",
                SERVO_1.getPosition());
    }

    public void stop() {
        SERVO_1.setPosition(fullyBack);
    }
}
