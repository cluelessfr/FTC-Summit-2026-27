package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Red Active Support Auton Red Paths", group = "Test")
public class ActiveSupportAutonRed extends PedroPathTest {
    @Override
    protected org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance trackingAlliance() {
        return org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return pose(34.80973813420621, 8.347381342062185, 90);
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        Pose point1 = new Pose(34.92553191489363, 14.230769230769207);
        Pose point2 = new Pose(9.570651500180173, 99.84554247609162);

        return new Leg[] {
                new Leg(line(start, point1)
                        .linear(Math.toRadians(90), Math.toRadians(90)), 2500),
                new Leg(curve(point1, new Pose(19.419405184783876, 56.37210802929276), point2)
                        .reverseTangent())
        };
    }
}
