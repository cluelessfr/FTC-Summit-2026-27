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
        flywheel = new FlywheelMotor(hardwareMap, FlywheelMotor.Alliance.BLUE);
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
        return pose(86.2222, 133.4047, 270);
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        return buildFullSendRoute(start);
    }

    static Leg[] buildFullSendRoute(Pose start) {
        Pose point1 = new Pose(85.8748, 133.2668);
        Pose point2 = new Pose(132.4239630791999, 122.53372281982621);
        Pose pickupEnd = new Pose(135.63, 127.89);
        Pose point3 = new Pose(107.03161799550004, 12.822668181734556);
        Pose point4 = new Pose(91.49810441652689, 23.414294150912283);
        Pose flowerEnd = new Pose(92.54, 14.26);
        Pose point6 = new Pose(131.3338, 28.281);

        return new Leg[] {
                new Leg(line(start, point1)
                        .linear(Math.toRadians(270), Math.toRadians(270)), 5000),
                new Leg(curve(point1, new Pose(110.3678, 95.8608), point2)
                        .linear(Math.toRadians(270), Math.toRadians(90))),
                new Leg(line(point2, pickupEnd).constant(Math.toRadians(90)), 1000),
                new Leg(curve(pickupEnd, new Pose(115.1537, 106.295), point3)
                        .linear(Math.toRadians(90), Math.toRadians(180)), 3000),
                new Leg(line(point3, point4)
                        .linear(Math.toRadians(180), Math.toRadians(280))),
                new Leg(line(point4, flowerEnd)
                        .constant(Math.toRadians(280)), 6000),
                new Leg(curve(flowerEnd, new Pose(108.5026, 34.0195), point6)
                        .linear(Math.toRadians(280), Math.toRadians(180)))
        };
    }
}
