package org.firstinspires.ftc.teamcode.intakeTest;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor.BlobCriteria;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor.BlobFilter;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import org.opencv.core.Scalar;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

@TeleOp(name = "Pollen Tracker", group = "Vision")
public class PollenTracker extends LinearOpMode {

    // Yellow pollen color range
    private static final ColorRange POLLEN_YELLOW =
            new ColorRange(
                    ColorSpace.HSV,
                    new Scalar(15, 110, 100),
                    new Scalar(38, 255, 255)
            );

    // Blob filtering thresholds (Tune min/max area on your actual robot)
    private static final double MIN_BLOB_AREA = 150.0;
    private static final double MAX_BLOB_AREA = 6000.0;
    private static final double MIN_CIRCULARITY = 0.45; // 1.0 is a perfect circle

    // Tracking & confirmation parameters
    private static final double MAX_MATCH_DISTANCE = 65.0; // Increased to handle robot rotation
    private static final long TRACK_TIMEOUT_MS = 1500;     // Survives brief occlusions
    private static final int CONFIRMATION_FRAMES = 4;      // Must be seen 4 times before counting

    // Stores pollen currently being tracked
    private final ArrayList<PollenTrack> tracks = new ArrayList<>();

    // Total number of confirmed unique pollen pieces detected
    private int totalPollenCount = 0;

    // Assigns unique IDs to confirmed pollen
    private int nextConfirmedID = 1;

    // Represents one tracked pollen candidate
    private static class PollenTrack {
        int id = -1; // Assigned only once confirmed
        double x;
        double y;
        long lastSeen;
        int framesSeen;
        boolean matched;
        boolean counted;

        PollenTrack(double x, double y) {
            this.x = x;
            this.y = y;
            this.lastSeen = System.currentTimeMillis();
            this.framesSeen = 1;
            this.matched = true;
            this.counted = false;
        }
    }

    @Override
    public void runOpMode() {

        VisionPortal visionPortal = null;

        try {
            // Initialize color detection
            ColorBlobLocatorProcessor colorLocator =
                    new ColorBlobLocatorProcessor.Builder()
                            .setTargetColorRange(POLLEN_YELLOW)
                            .setContourMode(
                                    ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY
                            )
                            .setRoi(
                                    ImageRegion.asImageCoordinates(
                                            40, 20, 280, 220
                                    )
                            )
                            .setDrawContours(true)
                            .setBlurSize(5)
                            .build();

            // Filter out tiny glare specks and non-round yellow field elements
            colorLocator.addFilter(
                    new BlobFilter(BlobCriteria.BY_CONTOUR_AREA, MIN_BLOB_AREA, MAX_BLOB_AREA)
            );
            colorLocator.addFilter(
                    new BlobFilter(BlobCriteria.BY_CIRCULARITY, MIN_CIRCULARITY, 1.0)
            );

            // Connect Logitech C270
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                    .setCameraResolution(new Size(320, 240))
                    .addProcessor(colorLocator)
                    .build();

            // Configure persistent telemetry log capacity
            telemetry.log().setCapacity(6);

            // Wait for camera
            while (!isStopRequested()
                    && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                sleep(20);
            }

            if (isStopRequested()) {
                return;
            }

            telemetry.addLine("Camera ready");
            telemetry.addLine("Pollen tracking initialized");
            telemetry.update();

            waitForStart();

            while (opModeIsActive()) {

                List<ColorBlobLocatorProcessor.Blob> blobs = colorLocator.getBlobs();
                long currentTime = System.currentTimeMillis();

                // Reset match flags for the new frame
                for (PollenTrack track : tracks) {
                    track.matched = false;
                }

                // Process each filtered pollen blob
                for (ColorBlobLocatorProcessor.Blob blob : blobs) {

                    double centerX = blob.getBoxFit().center.x;
                    double centerY = blob.getBoxFit().center.y;

                    PollenTrack bestMatch = null;
                    double closestDistance = MAX_MATCH_DISTANCE;

                    // Find the closest existing pollen track
                    for (PollenTrack track : tracks) {
                        if (track.matched) {
                            continue;
                        }
                        if (currentTime - track.lastSeen > TRACK_TIMEOUT_MS) {
                            continue;
                        }

                        double dx = centerX - track.x;
                        double dy = centerY - track.y;
                        double distance = Math.sqrt(dx * dx + dy * dy);

                        if (distance < closestDistance) {
                            closestDistance = distance;
                            bestMatch = track;
                        }
                    }

                    // Existing candidate/pollen found
                    if (bestMatch != null) {
                        bestMatch.x = centerX;
                        bestMatch.y = centerY;
                        bestMatch.lastSeen = currentTime;
                        bestMatch.matched = true;
                        bestMatch.framesSeen++;

                        // Officially count only after seeing it across multiple frames
                        if (!bestMatch.counted && bestMatch.framesSeen >= CONFIRMATION_FRAMES) {
                            bestMatch.counted = true;
                            bestMatch.id = nextConfirmedID++;
                            totalPollenCount++;

                            // Logs persistently at the bottom of the Driver Station
                            telemetry.log().add("Confirmed Pollen #" + bestMatch.id);
                        }
                    }
                    // New unconfirmed candidate
                    else {
                        tracks.add(new PollenTrack(centerX, centerY));
                    }
                }

                // Remove expired tracks
                Iterator<PollenTrack> iterator = tracks.iterator();
                while (iterator.hasNext()) {
                    PollenTrack track = iterator.next();
                    if (currentTime - track.lastSeen > TRACK_TIMEOUT_MS) {
                        iterator.remove();
                    }
                }

                // Display live dashboard
                telemetry.addLine("=== POLLEN TRACKER ===");
                telemetry.addData("Blobs Passing Filter", blobs.size());
                telemetry.addData("Total Unique Pollen", totalPollenCount);
                telemetry.addLine(" ");

                // Display only confirmed active pollen
                for (PollenTrack track : tracks) {
                    if (track.counted) {
                        telemetry.addData(
                                "Pollen #" + track.id,
                                "X: %.1f | Y: %.1f",
                                track.x,
                                track.y
                        );
                    }
                }

                telemetry.update();
                sleep(30);
            }

        } finally {
            if (visionPortal != null) {
                visionPortal.close();
            }
        }
    }
}