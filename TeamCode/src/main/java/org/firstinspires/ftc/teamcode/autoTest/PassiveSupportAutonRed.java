package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.api.Paths.curve;

@Autonomous(name = "Red Passive Support Auton Red Paths", group = "Test")
public class PassiveSupportAutonRed extends PedroPathTest {
    @Override
    protected Pose startPose() {
        return pose(8.64034369885433, 73.4234860883797, 0);
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        Pose point1 = new Pose(8.823986336710924, 99.84156593338732);

        return new Leg[] {
                new Leg(curve(start, new Pose(48.597406699044214, 90.89383185932496), point1)
                        .linear(Math.toRadians(0), Math.toRadians(0)))
        };
    }
}
