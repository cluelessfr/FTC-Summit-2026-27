package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.api.Paths.curve;

@Autonomous(name = "Blue Passive Support Auton Blue Paths", group = "Test")
public class PassiveSupportAutonBlue extends PedroPathTest {
    @Override
    protected Pose startPose() {
        return pose(133.0028641571195, 70.64443535188217, 180);
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        Pose point1 = new Pose(133.41809435635088, 39.165624853190906);

        return new Leg[] {
                new Leg(curve(start, new Pose(81.8830980325624, 61.29040383628892), point1)
                        .linear(Math.toRadians(180), Math.toRadians(180)))
        };
    }
}
