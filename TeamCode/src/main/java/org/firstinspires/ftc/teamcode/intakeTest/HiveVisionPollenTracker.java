package org.firstinspires.ftc.teamcode.intakeTest;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

@TeleOp(name = "Hive Vision Pollen Tracker", group = "Vision")
public class HiveVisionPollenTracker extends LinearOpMode {


    private static final float MIN_CONFIDENCE = 0.35f;
    private static final double MAX_MATCH_DISTANCE = 130.0;
    private static final double MIN_SEPARATION_DISTANCE = 35.0;
    private static final long TRACK_TIMEOUT_MS = 2000;
    private static final int CONFIRMATION_FRAMES = 4;

    private final ArrayList<PollenTrack> tracks = new ArrayList<>();
    private int totalPollenCount = 0;
    private int nextConfirmedID = 1;

    private static class PollenTrack {
        int id = -1;
        double x, y;
        long lastSeen;
        int framesSeen = 1;
        boolean matched = true;
        boolean counted = false;

        PollenTrack(double x, double y) {
            this.x = x;
            this.y = y;
            this.lastSeen = System.currentTimeMillis();
        }
    }

    @Override
    public void runOpMode() {
        HiveVisionProcessor hiveProcessor = new HiveVisionProcessor(MIN_CONFIDENCE);
        VisionPortal visionPortal = null;

        try {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                    .setCameraResolution(new Size(320, 240))
                    .addProcessor(hiveProcessor)
                    .build();

            telemetry.log().setCapacity(6);

            while (!isStopRequested()
                    && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                sleep(20);
            }

            if (isStopRequested()) {
                return;
            }

            telemetry.addLine("Hive Vision v2.0.0 Ready");
            telemetry.update();

            waitForStart();

            while (opModeIsActive()) {
                List<HiveVisionProcessor.Detection> detections = hiveProcessor.getPollenDetections();
                long currentTime = System.currentTimeMillis();

                for (PollenTrack track : tracks) {
                    track.matched = false;
                }

                for (HiveVisionProcessor.Detection det : detections) {
                    double centerX = det.box.centerX();
                    double centerY = det.box.centerY();

                    // 1. Skip duplicate overlapping boxes on a pollen piece already matched this frame
                    boolean isDuplicateBox = false;
                    for (PollenTrack track : tracks) {
                        if (track.matched
                                && Math.hypot(centerX - track.x, centerY - track.y) < MIN_SEPARATION_DISTANCE) {
                            isDuplicateBox = true;
                            break;
                        }
                    }
                    if (isDuplicateBox) {
                        continue;
                    }

                    // 2. Match to closest unmatched existing track
                    PollenTrack bestMatch = null;
                    double closestDistance = MAX_MATCH_DISTANCE;

                    for (PollenTrack track : tracks) {
                        if (track.matched || currentTime - track.lastSeen > TRACK_TIMEOUT_MS) {
                            continue;
                        }
                        double distance = Math.hypot(centerX - track.x, centerY - track.y);
                        if (distance < closestDistance) {
                            closestDistance = distance;
                            bestMatch = track;
                        }
                    }

                    if (bestMatch != null) {
                        bestMatch.x = centerX;
                        bestMatch.y = centerY;
                        bestMatch.lastSeen = currentTime;
                        bestMatch.matched = true;
                        bestMatch.framesSeen++;

                        if (!bestMatch.counted && bestMatch.framesSeen >= CONFIRMATION_FRAMES) {
                            bestMatch.counted = true;
                            bestMatch.id = nextConfirmedID++;
                            totalPollenCount++;
                            telemetry.log().add(String.format(
                                    "Confirmed Pollen #%d (%.0f%%)",
                                    bestMatch.id, det.confidence * 100));
                        }
                    } else {
                        tracks.add(new PollenTrack(centerX, centerY));
                    }
                }

                Iterator<PollenTrack> iterator = tracks.iterator();
                while (iterator.hasNext()) {
                    if (currentTime - iterator.next().lastSeen > TRACK_TIMEOUT_MS) {
                        iterator.remove();
                    }
                }

                telemetry.addLine("=== HIVE VISION POLLEN TRACKER ===");
                telemetry.addData("Visible Pollen", detections.size());
                telemetry.addData("Total Unique Pollen", totalPollenCount);
                telemetry.addData("Model Info", hiveProcessor.getTensorDebugInfo());
                telemetry.update();

                sleep(30);
            }
        } finally {
            if (visionPortal != null) {
                visionPortal.close();
            }
            hiveProcessor.close();
        }
    }
}