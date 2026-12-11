package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class autonpaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // =========================================================
    // 1. FULL SEND AUTON (In front of hive)
    // =========================================================
    public final Pose hiveStart = poseFactory.of(54.4947, 8.1158, 90);
    private final Pose hivePath1Start = poseFactory.of(54.3789, 8.2095, 90);
    private final Pose hivePath1End = poseFactory.of(54.3789, 8.2095, 90);
    private final Pose hivePoint2Start = poseFactory.of(54.3789, 8.2095, 90);
    private final Pose hivePoint2 = poseFactory.of(8.346, 9.1327, 270);
    private final Pose hivePoint2Control1 = poseFactory.of(27.9473, 53.1559, 0);
    private final Pose hivePoint3Start = poseFactory.of(8.346, 9.1327, 270);
    private final Pose hivePoint3 = poseFactory.of(30.7029, 133.0964, 0);
    private final Pose hivePoint3Control1 = poseFactory.of(38.3526, 115.196, 0);
    private final Pose hivePoint4Start = poseFactory.of(30.7029, 133.0964, 0);
    private final Pose hivePoint4 = poseFactory.of(39.839, 133.0287, 0);
    private final Pose hivePoint5 = poseFactory.of(9.7126, 114.6188, 91.2318);
    private final Pose hivePoint5Control1 = poseFactory.of(9.2811, 134.6879, 0);

    public Path hivePath1() {
        return Paths.line(hivePath1Start, hivePath1End).linear(hivePath1Start, hivePath1End);
    }

    public Path hivePath2() {
        return Paths.curve(hivePoint2Start, hivePoint2Control1, hivePoint2).linear(hivePoint2Start, hivePoint2);
    }

    public Path hivePath3() {
        return Paths.curve(hivePoint3Start, hivePoint3Control1, hivePoint3).linear(hivePoint3Start, hivePoint3);
    }

    public Path hivePath4() {
        return Paths.line(hivePoint4Start, hivePoint4).linear(hivePoint4Start, hivePoint4);
    }

    public Path hivePath5() {
        return Paths.curve(hivePoint4, hivePoint5Control1, hivePoint5).reverseTangent();
    }

    // =========================================================
    // 2. OTHER FULL SEND AUTON (Adjacent side)
    // =========================================================
    public final Pose otherStart = poseFactory.of(9.1035, 28.4955, 0);
    private final Pose otherPath1Start = poseFactory.of(48.8208, 22.3363, 90);
    private final Pose otherPath1End = poseFactory.of(48.8208, 22.3363, 90);
    private final Pose otherPoint2Start = poseFactory.of(48.8208, 22.3363, 90);
    private final Pose otherPoint2 = poseFactory.of(8.346, 9.1327, 270);
    private final Pose otherPoint2Control1 = poseFactory.of(27.9473, 53.1559, 0);
    private final Pose otherPoint3Start = poseFactory.of(8.346, 9.1327, 270);
    private final Pose otherPoint3 = poseFactory.of(30.7029, 133.0964, 0);
    private final Pose otherPoint3Control1 = poseFactory.of(38.3526, 115.196, 0);
    private final Pose otherPoint4Start = poseFactory.of(30.7029, 133.0964, 0);
    private final Pose otherPoint4 = poseFactory.of(39.839, 133.0287, 0);
    private final Pose otherPoint5 = poseFactory.of(9.7126, 114.6188, 91.2318);
    private final Pose otherPoint5Control1 = poseFactory.of(9.2811, 134.6879, 0);

    public Path otherPath1() {
        return Paths.line(otherPath1Start, otherPath1End).linear(otherPath1Start, otherPath1End);
    }

    public Path otherPath2() {
        return Paths.curve(otherPoint2Start, otherPoint2Control1, otherPoint2).linear(otherPoint2Start, otherPoint2);
    }

    public Path otherPath3() {
        return Paths.curve(otherPoint3Start, otherPoint3Control1, otherPoint3).linear(otherPoint3Start, otherPoint3);
    }

    public Path otherPath4() {
        return Paths.line(otherPoint4Start, otherPoint4).linear(otherPoint4Start, otherPoint4);
    }

    public Path otherPath5() {
        return Paths.curve(otherPoint4, otherPoint5Control1, otherPoint5).reverseTangent();
    }

    // =========================================================
    // 3. SUPPORT AUTON (Top left perimeter)
    // =========================================================
    public final Pose supportStart = poseFactory.of(22.304, 132.4783, 0);
    private final Pose supportPath1Start = poseFactory.of(22.1882, 132.3404, 0);
    private final Pose supportPath1End = poseFactory.of(22.1882, 132.3404, 0);
    private final Pose supportPoint2Start = poseFactory.of(22.1882, 132.3404, 0);
    private final Pose supportPoint2 = poseFactory.of(39.1152, 131.9232, 0);
    private final Pose supportPoint3 = poseFactory.of(11.5117, 112.5837, 92.7402);
    private final Pose supportPoint3Control1 = poseFactory.of(10.5301, 133.093, 0);

    public Path supportPath1() {
        return Paths.line(supportPath1Start, supportPath1End).linear(supportPath1Start, supportPath1End);
    }

    public Path supportPath2() {
        return Paths.line(supportPoint2Start, supportPoint2).linear(supportPoint2Start, supportPoint2);
    }

    public Path supportPath3() {
        return Paths.curve(supportPoint2, supportPoint3Control1, supportPoint3).reverseTangent();
    }

    // =========================================================
    // 4. BLUE HIVE AUTON ROUTE
    // =========================================================
    public final Pose blueHiveStart = poseFactory.of(86.2222, 133.4047, 270);
    private final Pose blueHivePath1Start = poseFactory.of(86.2222, 133.4047, 270);
    private final Pose blueHivePath1End = poseFactory.of(85.8748, 133.2668, 270);
    private final Pose blueHivePoint2Start = poseFactory.of(85.8748, 133.2668, 270);
    private final Pose blueHivePoint2 = poseFactory.of(131.8522, 130.7585, 90);
    private final Pose blueHivePoint2Control1 = poseFactory.of(110.3678, 95.8608, 0);
    private final Pose blueHivePoint3Start = poseFactory.of(131.8522, 130.7585, 90);
    private final Pose blueHivePoint3 = poseFactory.of(110.4574, 9.5554, 180);
    private final Pose blueHivePoint3Control1 = poseFactory.of(104.8834, 29.7887, 0);
    private final Pose blueHivePoint4Start = poseFactory.of(110.4574, 9.5554, 180);
    private final Pose blueHivePoint4 = poseFactory.of(104.3328, 11.8195, 180);
    private final Pose blueHivePoint5 = poseFactory.of(131.3338, 28.281, -94.4796);
    private final Pose blueHivePoint5Control1 = poseFactory.of(129.6531, 6.8275, 0);

    public Path blueHivePath1() {
        return Paths.line(blueHivePath1Start, blueHivePath1End).linear(blueHivePath1Start, blueHivePath1End);
    }

    public Path blueHivePath2() {
        return Paths.curve(blueHivePoint2Start, blueHivePoint2Control1, blueHivePoint2).linear(blueHivePoint2Start, blueHivePoint2);
    }

    public Path blueHivePath3() {
        return Paths.curve(blueHivePoint3Start, blueHivePoint3Control1, blueHivePoint3).linear(blueHivePoint3Start, blueHivePoint3);
    }

    public Path blueHivePath4() {
        return Paths.line(blueHivePoint4Start, blueHivePoint4).linear(blueHivePoint4Start, blueHivePoint4);
    }

    public Path blueHivePath5() {
        return Paths.curve(blueHivePoint4, blueHivePoint5Control1, blueHivePoint5).reverseTangent();
    }

    // =========================================================
    // 5. BLUE PASSIVE SUPPORT ROUTE
    // =========================================================
    public final Pose bluePassiveSupportStart = poseFactory.of(133.0029, 70.6444, 180);
    private final Pose bluePassiveSupportPoint1 = poseFactory.of(133.4181, 39.1656, 180);
    private final Pose bluePassiveSupportPoint1Control1 = poseFactory.of(81.8831, 61.2904, 0);

    public Path bluePassiveSupportPath1() {
        return Paths.curve(bluePassiveSupportStart, bluePassiveSupportPoint1Control1, bluePassiveSupportPoint1)
                .linear(bluePassiveSupportStart, bluePassiveSupportPoint1);
    }
}
