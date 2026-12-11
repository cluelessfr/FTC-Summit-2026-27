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
    private final Pose blueHivePoint3 = poseFactory.of(111.3838, 9.3239, 180);
    private final Pose blueHivePoint3Control1 = poseFactory.of(104.8834, 29.7887, 0);
    private final Pose blueHivePoint4Start = poseFactory.of(111.3838, 9.3239, 180);
    private final Pose blueHivePoint4 = poseFactory.of(106.6487, 11.3563, 180);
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

    // =========================================================
    // 6. BLUE ACTIVE SUPPORT ROUTE
    // =========================================================
    public final Pose blueActiveSupportStart = poseFactory.of(107.7598, 133.4047, 270);
    private final Pose blueActiveSupportPath1End = poseFactory.of(107.644, 119.1399, 270);
    private final Pose blueActiveSupportPoint2 = poseFactory.of(131.3338, 44.7237, 180);
    private final Pose blueActiveSupportPoint2Control1 = poseFactory.of(128.9583, 95.5256, 0);

    public Path blueActiveSupportPath1() {
        return Paths.line(blueActiveSupportStart, blueActiveSupportPath1End)
                .linear(blueActiveSupportStart, blueActiveSupportPath1End);
    }

    public Path blueActiveSupportPath2() {
        return Paths.curve(blueActiveSupportPath1End, blueActiveSupportPoint2Control1, blueActiveSupportPoint2)
                .linear(blueActiveSupportPath1End, blueActiveSupportPoint2);
    }

    // =========================================================
    // 7. RED HIVE AUTON ROUTE
    // =========================================================
    public final Pose redHiveStart = poseFactory.of(55.1894, 8.8106, 90);
    private final Pose redHivePoint1 = poseFactory.of(55.1415, 11.6067, 90);
    private final Pose redHivePoint2Start = poseFactory.of(55.1415, 11.6067, 90);
    private final Pose redHivePoint2 = poseFactory.of(10.5649, 11.0215, 270);
    private final Pose redHivePoint2Control1 = poseFactory.of(28.3175, 45.1523, 0);
    private final Pose redHivePoint3Start = poseFactory.of(10.5649, 11.0215, 270);
    private final Pose redHivePoint3 = poseFactory.of(33.0981, 130.1178, 0);
    private final Pose redHivePoint3Control1 = poseFactory.of(38.9345, 114.1746, 0);
    private final Pose redHivePoint4Start = poseFactory.of(33.0981, 130.1178, 0);
    private final Pose redHivePoint4 = poseFactory.of(37.3745, 130.0876, 0);
    private final Pose redHivePoint5Start = poseFactory.of(37.3745, 130.0876, 0);
    private final Pose redHivePoint5 = poseFactory.of(12.0432, 114.2486, 0);
    private final Pose redHivePoint5Control1 = poseFactory.of(10.5091, 138.1316, 0);

    public Path redHivePath1() {
        return Paths.line(redHiveStart, redHivePoint1).linear(redHiveStart, redHivePoint1);
    }

    public Path redHivePath2() {
        return Paths.curve(redHivePoint2Start, redHivePoint2Control1, redHivePoint2).linear(redHivePoint2Start, redHivePoint2);
    }

    public Path redHivePath3() {
        return Paths.curve(redHivePoint3Start, redHivePoint3Control1, redHivePoint3).linear(redHivePoint3Start, redHivePoint3);
    }

    public Path redHivePath4() {
        return Paths.line(redHivePoint4Start, redHivePoint4).linear(redHivePoint4Start, redHivePoint4);
    }

    public Path redHivePath5() {
        return Paths.curve(redHivePoint5Start, redHivePoint5Control1, redHivePoint5).linear(redHivePoint5Start, redHivePoint5);
    }

    // =========================================================
    // 8. RED PASSIVE SUPPORT ROUTE
    // =========================================================
    public final Pose redPassiveSupportStart = poseFactory.of(8.1772, 72.9603, 0);
    private final Pose redPassiveSupportPoint1 = poseFactory.of(8.824, 99.8416, 0);
    private final Pose redPassiveSupportPoint1Control1 = poseFactory.of(48.5974, 85.1041, 0);

    public Path redPassiveSupportPath1() {
        return Paths.curve(redPassiveSupportStart, redPassiveSupportPoint1Control1, redPassiveSupportPoint1)
                .linear(redPassiveSupportStart, redPassiveSupportPoint1);
    }

    // =========================================================
    // 9. RED ACTIVE SUPPORT ROUTE
    // =========================================================
    public final Pose redActiveSupportStart = poseFactory.of(40.3678, 8.579, 90);
    private final Pose redActiveSupportPath1End = poseFactory.of(40.252, 15.3887, 90);
    private final Pose redActiveSupportPoint2 = poseFactory.of(8.824, 99.8416, 0);
    private final Pose redActiveSupportPoint2Control1 = poseFactory.of(20.1121, 36.9339, 0);

    public Path redActiveSupportPath1() {
        return Paths.line(redActiveSupportStart, redActiveSupportPath1End)
                .linear(redActiveSupportStart, redActiveSupportPath1End);
    }

    public Path redActiveSupportPath2() {
        return Paths.curve(redActiveSupportPath1End, redActiveSupportPoint2Control1, redActiveSupportPoint2)
                .linear(redActiveSupportPath1End, redActiveSupportPoint2);
    }
}
