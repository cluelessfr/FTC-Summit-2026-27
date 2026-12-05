package org.firstinspires.ftc.teamcode.intakeTest;

import android.content.Context;
import android.content.res.AssetFileDescriptor;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.tensorflow.lite.Interpreter;

import java.io.FileInputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.MappedByteBuffer;
import java.nio.channels.FileChannel;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.locks.ReentrantLock;

public class HiveVisionProcessor implements VisionProcessor {

    static final String LOG_TAG = "HiveIntakeVision";
    static final int POLLEN = 0;
    static final int RED_NECTAR = 1;
    static final int BLUE_NECTAR = 2;
    private static final String[] LABELS = {"Pollen", "Red Nectar", "Blue Nectar"};
    private static final int[] COLORS = {Color.YELLOW, Color.RED, Color.CYAN};

    static final class FrameResult {
        final List<Detection> detections;
        final int[] trackIds;
        final int[] visible;
        final int[] counts;
        final int lastCountedId;
        final int peakVisible;
        final int singleFrameCount;
        final int mergedBoxes;
        final double processedFps;
        final double inferenceMs;
        final double worstGapMs;

        FrameResult(List<Detection> detections, int[] trackIds, int[] visible, int[] counts, int lastCountedId,
                    int peakVisible, int singleFrameCount,
                    int mergedBoxes, double processedFps, double inferenceMs, double worstGapMs) {
            this.detections = Collections.unmodifiableList(detections);
            this.trackIds = trackIds;
            this.visible = visible;
            this.counts = counts;
            this.lastCountedId = lastCountedId;
            this.peakVisible = peakVisible;
            this.singleFrameCount = singleFrameCount;
            this.mergedBoxes = mergedBoxes;
            this.processedFps = processedFps;
            this.inferenceMs = inferenceMs;
            this.worstGapMs = worstGapMs;
        }
    }

    private static final class Detection extends IntakePieceCounter.Observation {
        final RectF box;

        Detection(int classId, float confidence, RectF box) {
            super(classId, confidence, box.centerX(), box.centerY(), box.width(), box.height());
            this.box = box;
        }
    }

    private static final String MODEL_FILE = "best_limelight3a_ssd_mobilenetv2_300x300_v2_int8_dets25.tflite";
    private static final int INPUT_SIZE = 300;
    private static final int MAX_DETECTIONS = 25;
    private static final int[] NO_TRACK_IDS = new int[0];
    // Interpreter output order for this export, which differs from Detection_PostProcess order.
    // The two [1, 25] tensors are scores (:1) and classes (:2), respectively.
    private static final int SCORES_OUTPUT = 0;
    private static final int BOXES_OUTPUT = 1;
    private static final int COUNT_OUTPUT = 2;
    private static final int CLASSES_OUTPUT = 3;

    private final ReentrantLock callbackLock = new ReentrantLock();
    private volatile boolean stopping;
    private boolean released;
    private Interpreter interpreter;
    private ByteBuffer inputBuffer;
    private final Mat resizedMat = new Mat();
    private final Mat rgbMat = new Mat();
    private byte[] rgbBytes;

    private final float[][][] boxes = new float[1][MAX_DETECTIONS][4];
    private final float[][] classes = new float[1][MAX_DETECTIONS];
    private final float[][] scores = new float[1][MAX_DETECTIONS];
    private final float[] num = new float[1];
    private final Map<Integer, Object> outputMap = new HashMap<>();
    private Object[] modelInputs;

    private final IntakePieceCounter counter = new IntakePieceCounter(LABELS.length);
    private volatile boolean counting;
    private long lastCaptureTime = Long.MIN_VALUE;
    private double framePeriodMs;
    private double meanInferenceMs;
    private double worstRunGapMs;
    private boolean hasCountedFrame;
    private int peakVisible;
    private int mergedBoxes;
    private volatile FrameResult latestFrame;

    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();

    public HiveVisionProcessor() {
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(4.0f);

        textPaint.setTextSize(26.0f);
        textPaint.setStyle(Paint.Style.FILL);
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        callbackLock.lock();
        try {
            if (!stopping && interpreter == null) {
                initializeModel();
            }
        } finally {
            finishCallback();
        }
    }

    private void initializeModel() {
        try {
            Context context = AppUtil.getDefContext();
            MappedByteBuffer modelBuffer = loadModelFile(context, MODEL_FILE);

            Interpreter.Options options = new Interpreter.Options();
            options.setNumThreads(4);
            interpreter = new Interpreter(modelBuffer, options);

            inputBuffer = ByteBuffer.allocateDirect(INPUT_SIZE * INPUT_SIZE * 3);
            inputBuffer.order(ByteOrder.nativeOrder());
            rgbBytes = new byte[INPUT_SIZE * INPUT_SIZE * 3];
            modelInputs = new Object[]{inputBuffer};
            outputMap.put(BOXES_OUTPUT, boxes);
            outputMap.put(CLASSES_OUTPUT, classes);
            outputMap.put(SCORES_OUTPUT, scores);
            outputMap.put(COUNT_OUTPUT, num);
        } catch (IOException e) {
            throw new RuntimeException("Failed to load Hive Vision model: " + MODEL_FILE, e);
        }
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        callbackLock.lock();
        try {
            if (stopping || interpreter == null || captureTimeNanos <= lastCaptureTime) {
                return null;
            }
            return detectFrame(frame, captureTimeNanos);
        } finally {
            finishCallback();
        }
    }

    private FrameResult detectFrame(Mat frame, long captureTimeNanos) {
        boolean countFrame = counting;
        int frameW = frame.cols();
        int frameH = frame.rows();

        Imgproc.resize(frame, resizedMat, new Size(INPUT_SIZE, INPUT_SIZE));
        Imgproc.cvtColor(resizedMat, rgbMat, Imgproc.COLOR_RGBA2RGB);
        rgbMat.get(0, 0, rgbBytes);

        inputBuffer.rewind();
        inputBuffer.put(rgbBytes);
        inputBuffer.rewind();

        long inferenceStart = System.nanoTime();
        interpreter.runForMultipleInputsOutputs(modelInputs, outputMap);
        double inferenceMs = (System.nanoTime() - inferenceStart) * 1e-6;

        List<Detection> candidates = new ArrayList<>();
        int validCount = Math.max(0, Math.min(MAX_DETECTIONS, Math.round(num[0])));

        for (int i = 0; i < validCount; i++) {
            float score = scores[0][i];
            float rawClass = classes[0][i];
            int classId = (int) rawClass;

            if (score > 0.0f && score <= 1.0f
                    && rawClass == classId && classId >= POLLEN && classId < LABELS.length) {
                float top = boxes[0][i][0] * frameH;
                float left = boxes[0][i][1] * frameW;
                float bottom = boxes[0][i][2] * frameH;
                float right = boxes[0][i][3] * frameW;

                // Ignore degenerate zero-area boxes
                if (right > left && bottom > top) {
                    candidates.add(new Detection(classId, score, new RectF(left, top, right, bottom)));
                }
            }
        }

        List<Detection> results = IntakePieceCounter.distinctBalls(candidates);
        int[] visibleCounts = new int[LABELS.length];
        for (Detection detection : results) {
            visibleCounts[detection.classId]++;
        }

        if (lastCaptureTime != Long.MIN_VALUE) {
            double gapMs = (captureTimeNanos - lastCaptureTime) * 1e-6;
            framePeriodMs = framePeriodMs == 0 ? gapMs : 0.85 * framePeriodMs + 0.15 * gapMs;
            if (countFrame && hasCountedFrame) {
                worstRunGapMs = Math.max(worstRunGapMs, gapMs);
            }
        }
        lastCaptureTime = captureTimeNanos;
        meanInferenceMs = meanInferenceMs == 0 ? inferenceMs : 0.85 * meanInferenceMs + 0.15 * inferenceMs;

        int[] trackIds = NO_TRACK_IDS;
        if (countFrame) {
            trackIds = counter.update(results, captureTimeNanos);
            peakVisible = Math.max(peakVisible, results.size());
            mergedBoxes += candidates.size() - results.size();
            hasCountedFrame = true;
        }
        double processedFps = framePeriodMs > 0 ? 1000.0 / framePeriodMs : 0.0;
        FrameResult result = new FrameResult(results, trackIds, visibleCounts, counter.getCounts(),
                counter.getLastCountedId(), peakVisible,
                counter.getSingleFrameCount(), mergedBoxes, processedFps, meanInferenceMs, worstRunGapMs);
        latestFrame = result;
        return result;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        if (stopping || !(userContext instanceof FrameResult)) {
            return;
        }

        FrameResult frame = (FrameResult) userContext;
        for (int i = 0; i < frame.detections.size(); i++) {
            Detection det = frame.detections.get(i);
            boxPaint.setColor(COLORS[det.classId]);
            textPaint.setColor(COLORS[det.classId]);
            RectF scaled = new RectF(
                    det.box.left * scaleBmpPxToCanvasPx,
                    det.box.top * scaleBmpPxToCanvasPx,
                    det.box.right * scaleBmpPxToCanvasPx,
                    det.box.bottom * scaleBmpPxToCanvasPx
            );
            canvas.drawRect(scaled, boxPaint);
            String label = LABELS[det.classId];
            if (i < frame.trackIds.length && frame.trackIds[i] > 0) {
                label += " #" + frame.trackIds[i];
            }
            canvas.drawText(
                    String.format(Locale.US, "%s %.0f%%", label, det.confidence * 100),
                    scaled.left,
                    Math.max(30, scaled.top - 8),
                    textPaint
            );
        }
    }

    void startCounting() {
        counting = true;
    }

    FrameResult getLatestFrame() {
        return latestFrame;
    }

    public void close() {
        stopping = true;
        if (!callbackLock.tryLock()) {
            return;
        }
        try {
            if (released) {
                return;
            }
            released = true;
            try {
                if (interpreter != null) {
                    interpreter.close();
                    interpreter = null;
                }
            } finally {
                resizedMat.release();
                rgbMat.release();
            }
            RobotLog.ii(LOG_TAG, "Released detector resources");
        } finally {
            callbackLock.unlock();
        }
    }

    private void finishCallback() {
        callbackLock.unlock();
        // STOP requests shutdown without waiting for native inference.
        if (stopping) {
            close();
        }
    }

    private static MappedByteBuffer loadModelFile(Context context, String assetPath) throws IOException {
        AssetFileDescriptor descriptor = context.getAssets().openFd(assetPath);
        try (FileInputStream model = descriptor.createInputStream()) {
            return model.getChannel().map(FileChannel.MapMode.READ_ONLY,
                    descriptor.getStartOffset(), descriptor.getDeclaredLength());
        }
    }
}
