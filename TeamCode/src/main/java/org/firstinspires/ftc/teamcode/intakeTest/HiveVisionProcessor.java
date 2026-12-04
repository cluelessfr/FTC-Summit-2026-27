package org.firstinspires.ftc.teamcode.intakeTest;

import android.content.Context;
import android.content.res.AssetFileDescriptor;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;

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
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class HiveVisionProcessor implements VisionProcessor {

    public static class Detection {
        public final int classId;
        public final String label;
        public final float confidence;
        public final RectF box; // Camera pixel coordinates

        public Detection(int classId, String label, float confidence, RectF box) {
            this.classId = classId;
            this.label = label;
            this.confidence = confidence;
            this.box = box;
        }
    }

    private static final String MODEL_FILE = "best_limelight3a_ssd_mobilenetv2_300x300_v2_int8_dets25.tflite";
    private static final int INPUT_SIZE = 300;
    private static final int MAX_DETECTIONS = 25;
    private static final String[] LABELS = {"yellow_pollen", "red_nectar", "blue_nectar"};

    private final float minConfidence;
    private Interpreter interpreter;
    private ByteBuffer inputBuffer;

    private int boxesIdx = 0;
    private int classesIdx = 1;
    private int scoresIdx = 2;
    private int numIdx = 3;

    private final Mat resizedMat = new Mat();
    private final Mat rgbMat = new Mat();
    private byte[] rgbBytes;

    private volatile List<Detection> latestDetections = new ArrayList<>();
    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();

    public HiveVisionProcessor(float minConfidence) {
        this.minConfidence = minConfidence;

        boxPaint.setColor(Color.YELLOW);
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(4.0f);

        textPaint.setColor(Color.YELLOW);
        textPaint.setTextSize(28.0f);
        textPaint.setStyle(Paint.Style.FILL);
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        try {
            Context context = AppUtil.getDefContext();
            MappedByteBuffer modelBuffer = loadModelFile(context, MODEL_FILE);

            Interpreter.Options options = new Interpreter.Options();
            options.setNumThreads(4);
            interpreter = new Interpreter(modelBuffer, options);

            // Model expects uint8 [1, 300, 300, 3]
            inputBuffer = ByteBuffer.allocateDirect(INPUT_SIZE * INPUT_SIZE * 3);
            inputBuffer.order(ByteOrder.nativeOrder());
            rgbBytes = new byte[INPUT_SIZE * INPUT_SIZE * 3];

            // Map exact output tensor indices by shape/name
            for (int i = 0; i < interpreter.getOutputTensorCount(); i++) {
                int[] shape = interpreter.getOutputTensor(i).shape();
                String name = interpreter.getOutputTensor(i).name().toLowerCase();
                if (shape.length == 3 && shape[2] == 4) {
                    boxesIdx = i;
                } else if (shape.length == 1) {
                    numIdx = i;
                } else if (shape.length == 2 && shape[1] == MAX_DETECTIONS) {
                    if (name.contains("class") || name.contains(":1")) {
                        classesIdx = i;
                    } else if (name.contains("score") || name.contains(":2")) {
                        scoresIdx = i;
                    }
                }
            }
        } catch (IOException e) {
            throw new RuntimeException("Failed to load Hive Vision model: " + MODEL_FILE, e);
        }
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (interpreter == null) {
            return null;
        }

        int frameW = frame.cols();
        int frameH = frame.rows();

        // Resize to 300x300 and convert RGBA -> RGB (uint8)
        Imgproc.resize(frame, resizedMat, new Size(INPUT_SIZE, INPUT_SIZE));
        Imgproc.cvtColor(resizedMat, rgbMat, Imgproc.COLOR_RGBA2RGB);
        rgbMat.get(0, 0, rgbBytes);

        inputBuffer.rewind();
        inputBuffer.put(rgbBytes);

        float[][][] boxes = new float[1][MAX_DETECTIONS][4];
        float[][] classes = new float[1][MAX_DETECTIONS];
        float[][] scores = new float[1][MAX_DETECTIONS];
        float[] num = new float[1];

        Map<Integer, Object> outputMap = new HashMap<>();
        outputMap.put(boxesIdx, boxes);
        outputMap.put(classesIdx, classes);
        outputMap.put(scoresIdx, scores);
        outputMap.put(numIdx, num);

        interpreter.runForMultipleInputsOutputs(new Object[]{inputBuffer}, outputMap);

        List<Detection> results = new ArrayList<>();
        // Only trust slots where i < num[0]
        int validCount = Math.max(0, Math.min(MAX_DETECTIONS, (int) num[0]));

        for (int i = 0; i < validCount; i++) {
            float score = scores[0][i];
            int classId = Math.round(classes[0][i]);

            if (score >= minConfidence && classId >= 0 && classId < LABELS.length) {
                // Normalized [ymin, xmin, ymax, xmax] -> camera pixels
                float top = boxes[0][i][0] * frameH;
                float left = boxes[0][i][1] * frameW;
                float bottom = boxes[0][i][2] * frameH;
                float right = boxes[0][i][3] * frameW;

                results.add(new Detection(classId, LABELS[classId], score, new RectF(left, top, right, bottom)));
            }
        }

        latestDetections = results;
        return results;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        for (Detection det : latestDetections) {
            if (det.classId != 0) { // Only draw yellow_pollen (class 0)
                continue;
            }
            RectF scaled = new RectF(
                    det.box.left * scaleBmpPxToCanvasPx,
                    det.box.top * scaleBmpPxToCanvasPx,
                    det.box.right * scaleBmpPxToCanvasPx,
                    det.box.bottom * scaleBmpPxToCanvasPx
            );
            canvas.drawRect(scaled, boxPaint);
            canvas.drawText(
                    String.format("Pollen %.0f%%", det.confidence * 100),
                    scaled.left,
                    Math.max(30, scaled.top - 8),
                    textPaint
            );
        }
    }

    public List<Detection> getPollenDetections() {
        List<Detection> pollenOnly = new ArrayList<>();
        for (Detection det : latestDetections) {
            if (det.classId == 0) {
                pollenOnly.add(det);
            }
        }
        return pollenOnly;
    }

    public void close() {
        if (interpreter != null) {
            interpreter.close();
            interpreter = null;
        }
        resizedMat.release();
        rgbMat.release();
    }

    private static MappedByteBuffer loadModelFile(Context context, String assetPath) throws IOException {
        AssetFileDescriptor fileDescriptor = context.getAssets().openFd(assetPath);
        FileInputStream inputStream = new FileInputStream(fileDescriptor.getFileDescriptor());
        FileChannel fileChannel = inputStream.getChannel();
        long startOffset = fileDescriptor.getStartOffset();
        long declaredLength = fileDescriptor.getDeclaredLength();
        return fileChannel.map(FileChannel.MapMode.READ_ONLY, startOffset, declaredLength);
    }
}