package org.firstinspires.ftc.teamcode.intakeTest;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.Arrays;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "Hive Vision Pollen Tracker", group = "Vision")
public class HiveVisionPollenTracker extends LinearOpMode {
    private static final boolean SHOW_LIVE_VIEW_WHILE_RUNNING = false;
    private static final long INTAKE_EXPOSURE_MS = 5;

    @Override
    public void runOpMode() {
        HiveVisionProcessor hiveProcessor = new HiveVisionProcessor();
        try {
            VisionPortal visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                    .setCameraResolution(new Size(320, 240))
                    .addProcessor(hiveProcessor)
                    .build();

            boolean shortExposure = true;
            String exposureStatus = null;
            while (opModeInInit()) {
                VisionPortal.CameraState state = visionPortal.getCameraState();
                if (state == VisionPortal.CameraState.ERROR) {
                    telemetry.log().add("Camera error on configured webcam");
                    return;
                }
                if (gamepad1.yWasPressed()) {
                    shortExposure = !shortExposure;
                    exposureStatus = null;
                }
                if (exposureStatus == null && state == VisionPortal.CameraState.STREAMING) {
                    exposureStatus = configureExposure(visionPortal, shortExposure);
                }
                telemetry.addLine("Y / Triangle switches intake and automatic exposure in INIT.");
                reportVision(visionPortal, hiveProcessor.getLatestFrame(), exposureStatus);
                sleep(100);
            }

            if (isStopRequested()) {
                return;
            }

            if (!SHOW_LIVE_VIEW_WHILE_RUNNING) {
                visionPortal.stopLiveView();
            }
            hiveProcessor.startCounting();
            while (opModeIsActive()) {
                if (exposureStatus == null && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                    exposureStatus = configureExposure(visionPortal, shortExposure);
                }
                reportVision(visionPortal, hiveProcessor.getLatestFrame(), exposureStatus);
                sleep(100);
            }
        } finally {
            // The FTC SDK closes VisionPortal on OpMode stop.
            RobotLog.ii(HiveVisionProcessor.LOG_TAG, "Stopping Hive Vision Pollen Tracker");
            hiveProcessor.close();
        }
    }

    private String configureExposure(VisionPortal portal, boolean shortExposure) {
        try {
            ExposureControl control = portal.getCameraControl(ExposureControl.class);
            if (control == null || !control.isExposureSupported()) {
                return "Webcam exposure control unavailable";
            }
            ExposureControl.Mode previousMode = control.getMode();
            if (!shortExposure) {
                // The C270 calls its automatic exposure mode AperturePriority.
                if (previousMode == ExposureControl.Mode.AperturePriority
                        || (control.isModeSupported(ExposureControl.Mode.AperturePriority)
                        && control.setMode(ExposureControl.Mode.AperturePriority))) {
                    return "Automatic";
                }
                return "Automatic setting unavailable (" + previousMode + ")";
            }
            if (previousMode != ExposureControl.Mode.Manual) {
                if (!control.isModeSupported(ExposureControl.Mode.Manual)
                        || !control.setMode(ExposureControl.Mode.Manual)) {
                    return "Manual setting unavailable (" + previousMode + ")";
                }
                sleep(50);
            }
            TimeUnit units = TimeUnit.MICROSECONDS;
            long request = TimeUnit.MILLISECONDS.toMicros(INTAKE_EXPOSURE_MS);
            request = Math.max(control.getMinExposure(units), Math.min(control.getMaxExposure(units), request));
            if (!control.setExposure(request, units)) {
                if (previousMode != ExposureControl.Mode.Manual && previousMode != ExposureControl.Mode.Unknown) {
                    control.setMode(previousMode);
                }
                return "Webcam rejected short exposure";
            }
            long applied = control.getExposure(units);
            return applied > 0 ? String.format(Locale.US, "Manual %.1f ms", applied / 1000.0) : "Manual time unavailable";
        } catch (RuntimeException e) {
            RobotLog.ww(HiveVisionProcessor.LOG_TAG, "Unable to configure webcam exposure: %s", e.getMessage());
            return "Webcam exposure control unavailable";
        }
    }

    private void reportVision(VisionPortal portal, HiveVisionProcessor.FrameResult frame, String exposureStatus) {
        VisionPortal.CameraState state = portal.getCameraState();
        telemetry.addData("Webcam", state);
        telemetry.addData("Exposure", exposureStatus == null ? "Waiting for webcam" : exposureStatus);
        if (frame != null && state == VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Processed frames", "%.1f FPS | worst run gap %.0f ms",
                    frame.processedFps, frame.worstGapMs);
            telemetry.addData("Model inference", "%.0f ms avg", frame.inferenceMs);
        }
        reportCount("Pollen", HiveVisionProcessor.POLLEN, frame, state);
        reportCount("Red nectar", HiveVisionProcessor.RED_NECTAR, frame, state);
        reportCount("Blue nectar", HiveVisionProcessor.BLUE_NECTAR, frame, state);
        if (frame != null) {
            int visible = state == VisionPortal.CameraState.STREAMING ? frame.detections.size() : 0;
            telemetry.addData("All balls (visible / run peak)", "%d / %d", visible, frame.peakVisible);
            if (visible > 0 && frame.trackIds.length > 0) {
                telemetry.addData("Visible ball IDs", Arrays.toString(frame.trackIds));
            }
            if (frame.lastCountedId > 0) {
                telemetry.addData("Last counted ball", "#%d", frame.lastCountedId);
            }
            telemetry.addData("Overlapping boxes merged", frame.mergedBoxes);
            telemetry.addData("Single-frame pieces", frame.singleFrameCount);
        }
        telemetry.update();
    }

    private void reportCount(String label, int classId, HiveVisionProcessor.FrameResult frame,
                             VisionPortal.CameraState state) {
        if (frame != null) {
            int visible = state == VisionPortal.CameraState.STREAMING ? frame.visible[classId] : 0;
            telemetry.addData(label + " (visible / total)", "%d / %d", visible, frame.counts[classId]);
        }
    }
}
