package org.firstinspires.ftc.teamcode.autoTest;

import com.pedropathing.math.Pose;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelMotor;
import org.firstinspires.ftc.teamcode.flywheelTest.FlywheelStopper;
import org.firstinspires.ftc.teamcode.intakeTest.IntakeMotor;
import org.firstinspires.ftc.teamcode.intakeTest.FlowerMech;
import org.firstinspires.ftc.teamcode.intakeTest.TransferLoadPredictor;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Blue Full Send Auton Blue Paths", group = "Test")
public class FullSendAutonBlue extends PedroPathTest {
    private FlywheelMotor flywheel;
    private FlywheelStopper stopper;
    private IntakeMotor intake;
    private FlowerMech flower;
    private boolean flowerExtendStarted;
    private boolean flowerRetractStarted;
    private final Gamepad automaticControls = new Gamepad();
    private final TransferLoadPredictor loadPredictor = new TransferLoadPredictor();
    private int ballCount = -1;
    private boolean feedInProgress;
    private long resumeEstimateAt = Long.MIN_VALUE;

    @Override
    protected void initMechanisms() {
        intake = new IntakeMotor(hardwareMap);
        stopper = new FlywheelStopper(hardwareMap, false);
        flywheel = new FlywheelMotor(hardwareMap, FlywheelMotor.Alliance.valueOf(trackingAlliance().name()));
        flower = new FlowerMech(hardwareMap);
    }

    @Override
    protected void startMechanisms() {
        intake.runForward();
        flywheel.start();
    }

    @Override
    protected void updateMechanisms(Follower follower, PollenTurret turret, int legIndex,
                                    boolean waiting, double waitMillis) {
        long now = System.nanoTime();
        flower.update();
        if (legIndex == 3 && !flowerExtendStarted) {
            flower.out();
            flowerExtendStarted = true;
        }
        if (waiting && legIndex == 5 && waitMillis >= 3000 && !flowerRetractStarted) {
            flower.in();
            flowerRetractStarted = true;
        }
        flower.addTelemetry(telemetry);
        boolean feeding = waiting && ((legIndex == 0 && waitMillis >= 3000)
                || (legIndex == 3 && waitMillis >= 1000) || (legIndex == 5 && waitMillis >= 3000));
        stopper.setOpen(feeding);
        IntakeMotor.LoadSample sample = intake.sampleLoad();
        if (feeding) {
            feedInProgress = true;
        } else if (feedInProgress) {
            feedInProgress = false;
            loadPredictor.reset();
            ballCount = -1;
            resumeEstimateAt = now + 350_000_000L;
        } else if (now >= resumeEstimateAt) {
            ballCount = loadPredictor.update(sample.timeNanos, sample.intakeAmps,
                    sample.forward ? sample.transferAmps : Double.NaN, Double.NaN);
        }
        automaticControls.circle = feeding;
        Pose current = follower.pose();
        Pose2D pose = new Pose2D(DistanceUnit.INCH, current.x(), current.y(),
                AngleUnit.RADIANS, current.heading());
        Boolean audience = turret.getSelectedAudienceCell();
        FlywheelMotor.HiveSide side = audience == null ? null
                : audience ? FlywheelMotor.HiveSide.AUDIENCE : FlywheelMotor.HiveSide.BACK;
        double distance = turret.getMappedOpeningDistanceInches(current.x(), current.y());
        flywheel.updateForAllianceAutonomous(automaticControls, pose, side, distance, ballCount,
                sample.supplyVolts, stopper.isOpen());
        telemetry.addData("Estimated balls in transfer", ballCount < 0 ? "Unavailable" : ballCount);
        flywheel.addShotSelectionTelemetry(telemetry);
        flywheel.addTelemetry(telemetry);
        stopper.addTelemetry(telemetry);
    }

    @Override
    protected void stopMechanisms() {
        if (stopper != null) stopper.stop();
        if (flywheel != null) flywheel.stop();
        if (intake != null) intake.stop();
        if (flower != null) flower.stop();
    }

    @Override
    protected org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance trackingAlliance() {
        return org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance.BLUE;
    }

    @Override
    protected Pose startPose() {
        return routePose(86.2222, 133.4047, 270, rotateBlueRoute());
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        return buildFullSendRoute(start, rotateBlueRoute());
    }

    static Leg[] buildFullSendRoute(Pose start) {
        return buildFullSendRoute(start, false);
    }

    private static Leg[] buildFullSendRoute(Pose start, boolean rotated) {
        Pose point1 = routePose(85.8748, 133.2668, 0, rotated);
        Pose point2 = routePose(132.4239630791999, 122.53372281982621, 0, rotated);
        Pose pickupEnd = routePose(135.63, 127.89, 0, rotated);
        Pose point3 = routePose(107.03161799550004, 12.822668181734556, 0, rotated);
        Pose point4 = routePose(91.49810441652689, 23.414294150912283, 0, rotated);
        Pose flowerEnd = routePose(92.54, 12.76, 0, rotated);
        Pose point6 = routePose(131.3338, 28.281, 0, rotated);

        return new Leg[] {
                new Leg(line(start, point1)
                        .linear(routeHeading(270, rotated), routeHeading(270, rotated)), 5000),
                new Leg(curve(point1, routePose(110.3678, 95.8608, 0, rotated), point2)
                        .linear(routeHeading(270, rotated), routeHeading(90, rotated))),
                new Leg(line(point2, pickupEnd).constant(routeHeading(90, rotated)), 1000),
                new Leg(curve(pickupEnd, routePose(115.1537, 106.295, 0, rotated), point3)
                        .linear(routeHeading(90, rotated), routeHeading(180, rotated)), 3000),
                new Leg(line(point3, point4)
                        .linear(routeHeading(180, rotated), routeHeading(280, rotated))),
                new Leg(line(point4, flowerEnd)
                        .constant(routeHeading(280, rotated)), 6000),
                new Leg(curve(flowerEnd, routePose(108.5026, 34.0195, 0, rotated), point6)
                        .linear(routeHeading(280, rotated), routeHeading(180, rotated)))
        };
    }
}
