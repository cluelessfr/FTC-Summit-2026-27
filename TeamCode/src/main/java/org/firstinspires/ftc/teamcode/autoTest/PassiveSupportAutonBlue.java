package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.api.Paths.curve;

@Autonomous(name = "Blue Passive Support Auton Blue Paths", group = "Test")
public class PassiveSupportAutonBlue extends PedroPathTest {
    @Override
    protected Pose startPose() {
        return routePose(133.0028641571195, 70.64443535188217, 180, rotateBlueRoute());
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        boolean rotated = rotateBlueRoute();
        Pose point1 = routePose(133.41809435635088, 39.165624853190906, 0, rotated);

        return new Leg[] {
                new Leg(curve(start, routePose(81.8830980325624, 61.29040383628892, 0, rotated), point1)
                        .linear(routeHeading(180, rotated), routeHeading(180, rotated)))
        };
    }
}
