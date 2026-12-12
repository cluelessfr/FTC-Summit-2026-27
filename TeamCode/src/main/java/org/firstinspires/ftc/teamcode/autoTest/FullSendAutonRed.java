package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Red Full Send Auton Red Paths", group = "Test")
public class FullSendAutonRed extends PedroPathTest {
    @Override
    protected org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance trackingAlliance() {
        return org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return pose(55.18944353518821, 8.810556464811777, 90);
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        Pose point1 = new Pose(55.14149861167001, 11.606705049590246);
        Pose point2 = new Pose(10.564862721790531, 11.021495211974642);
        Pose point3 = new Pose(22.908198852764443, 131.2757598432617);
        Pose point4 = new Pose(34.82707507474307, 130.31915510108087);
        Pose point5 = new Pose(12.043178767535368, 114.24856969042229);

        return new Leg[] {
                new Leg(line(start, point1)
                        .linear(Math.toRadians(90), Math.toRadians(90)), 2500),
                new Leg(curve(point1, new Pose(28.31750957423885, 45.15230891876051), point2)
                        .linear(Math.toRadians(90), Math.toRadians(270)), 4000),
                new Leg(curve(point2, new Pose(32.78890150807138, 47.40931192774517), point3)
                        .linear(Math.toRadians(270), Math.toRadians(0)), 2500),
                new Leg(line(point3, point4)
                        .linear(Math.toRadians(0), Math.toRadians(0)), 5000),
                new Leg(curve(point4, new Pose(10.509096358569236, 138.1315934534084), point5)
                        .linear(Math.toRadians(0), Math.toRadians(0)))
        };
    }
}
