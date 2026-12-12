package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.turret.PollenTurret;

@Disabled
@Autonomous(name = "Blue Full Send Path and Flower Test", group = "Test")
public class FullSendBlueFlowerTest extends PedroPathTest {
    private CRServo flowerServo;

    @Override
    protected Pose startPose() {
        return pose(86.2222, 133.4047, 270);
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        return FullSendAutonBlue.buildFullSendRoute(start);
    }

    @Override
    protected void initMechanisms() {
        flowerServo = hardwareMap.get(CRServo.class, "flowerServo");
        flowerServo.setPower(0.0);
    }

    @Override
    protected void updateMechanisms(Follower follower, PollenTurret turret, int legIndex,
                                    boolean waiting, double waitMillis) {
        double power = 0.0;
        if (waiting && legIndex == 3 && waitMillis < 2600) {
            power = -1.0;
        } else if (waiting && legIndex == 5 && waitMillis >= 3000 && waitMillis < 5600) {
            power = 1.0;
        }
        flowerServo.setPower(power);
        telemetry.addData("Flower servo power", "%.1f", power);
    }

    @Override
    protected void stopMechanisms() {
        if (flowerServo != null) flowerServo.setPower(0.0);
    }
}
