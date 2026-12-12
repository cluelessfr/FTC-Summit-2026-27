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
import org.firstinspires.ftc.teamcode.intakeTest.TransferLoadPredictor;
import org.firstinspires.ftc.teamcode.turret.PollenTurret;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Blue Active Support Auton Blue Paths", group = "Test")
public class ActiveSupportAutonBlue extends PedroPathTest {
    private IntakeMotor intake;
    private FlywheelMotor flywheel;
    private FlywheelStopper stopper;
    private final Gamepad automaticControls = new Gamepad();
    private final TransferLoadPredictor loadPredictor = new TransferLoadPredictor();
    private int ballCount = -1;
    private boolean feedInProgress;
    private boolean mechanismsStopped;
    private long resumeEstimateAt = Long.MIN_VALUE;

    @Override
    protected void initMechanisms() {
        intake = new IntakeMotor(hardwareMap);
        stopper = new FlywheelStopper(hardwareMap, false);
        flywheel = new FlywheelMotor(hardwareMap, FlywheelMotor.Alliance.valueOf(trackingAlliance().name()));
    }

    @Override
    protected void startMechanisms() {
        intake.runForward();
        flywheel.start();
    }

    @Override
    protected void updateMechanisms(Follower follower, PollenTurret turret, int legIndex,
                                    boolean waiting, double waitMillis) {
        if (legIndex >= 2) {
            if (!mechanismsStopped) {
                stopMechanisms();
                mechanismsStopped = true;
            }
            telemetry.addData("Intake and flywheel", "Stopped after paths");
            return;
        }
        boolean feeding = legIndex == 0 && waiting && waitMillis >= 3000;
        stopper.setOpen(feeding);
        IntakeMotor.LoadSample sample = intake.sampleLoad();
        long now = System.nanoTime();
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
    }

    @Override
    protected org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance trackingAlliance() {
        return org.firstinspires.ftc.teamcode.turret.PollenTurret.Alliance.BLUE;
    }

    @Override
    protected Pose startPose() {
        return routePose(107.75981996726678, 133.40466448445173, 270, rotateBlueRoute());
    }

    @Override
    protected Leg[] buildRoute(Pose start) {
        boolean rotated = rotateBlueRoute();
        Pose point1 = routePose(107.6440261865794, 128.7494458393557, 0, rotated);
        Pose point2 = routePose(131.33380630397772, 44.723726326186, 0, rotated);

        return new Leg[] {
                new Leg(line(start, point1)
                        .linear(routeHeading(270, rotated), routeHeading(270, rotated)), 6000),
                new Leg(curve(point1, routePose(128.95829049609824, 95.52558308682087, 0, rotated), point2)
                        .linear(routeHeading(270, rotated), routeHeading(180, rotated)))
        };
    }
}
