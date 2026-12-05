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
import org.tensorflow.lite.DataType;
import org.tensorflow.lite.Interpreter;
import org.tensorflow.lite.Tensor;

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
        public final RectF box;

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
    // TF2 Object Detection API exports are 1-indexed (0 = background, 1 = yellow_pollen)
    private static final String[] LABELS = {"background", "yellow_pollen", "red_nectar", "blue_nectar"};

    private final float minConfidence;
    private Interpreter interpreter;
    private ByteBuffer inputBuffer;
    private DataType inputDataType = DataType.UINT8;

    // Hive Vision v2 Limelight3A TFLite output order:
    // 0: classes [1, 25], 1: boxes [1, 25, 4], 2: num [1], 3: scores [1, 25]
    private int classesIdx = 0;
    private int boxesIdx = 1;
    private int numIdx = 2;
    private int scoresIdx = 3;

    private final Mat resizedMat = new Mat();
    private final Mat rgbMat = new Mat();
    private byte[] rgbBytes;

    private volatile List<Detection> latestDetections = new ArrayList<>();
    private volatile String tensorDebugInfo = "Not initialized";
    private volatile String rawOutputDebug = "Waiting for frame...";

    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();

    public HiveVisionProcessor(float minConfidence) {
        this.minConfidence = minConfidence;

        boxPaint.setColor(Color.YELLOW);
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(4.0f);

        textPaint.setColor(Color.YELLOW);
        textPaint.setTextSize(26.0f);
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

            Tensor inTensor = interpreter.getInputTensor(0);
            inputDataType = inTensor.dataType();

            inputBuffer = ByteBuffer.allocateDirect(INPUT_SIZE * INPUT_SIZE * 3);
            inputBuffer.order(ByteOrder.nativeOrder());
            rgbBytes = new byte[INPUT_SIZE * INPUT_SIZE * 3];

            StringBuilder sb = new StringBuilder();
            sb.append("In:").append(inputDataType).append(" | ");

            // Dynamically identify boxes [1,25,4] and num [1], and pair the two [1,25] tensors
            List<Integer> twoDimIndices = new ArrayList<>();
            for (int i = 0; i < interpreter.getOutputTensorCount(); i++) {
                Tensor t = interpreter.getOutputTensor(i);
                int[] shape = t.shape();
                sb.append(i).append(":").append(t.name()).append(java.util.Arrays.toString(shape)).append(" ");

                if (shape.length == 3 && shape[2] == 4) {
                    boxesIdx = i;
                } else if (shape.length == 1) {
                    numIdx = i;
                } else if (shape.length == 2 && shape[1] == MAX_DETECTIONS) {
                    twoDimIndices.add(i);
                }
            }

            if (twoDimIndices.size() == 2) {
                int first = twoDimIndices.get(0);
                int second = twoDimIndices.get(1);
                String firstName = interpreter.getOutputTensor(first).name().toLowerCase();
                String secondName = interpreter.getOutputTensor(second).name().toLowerCase();

                if (firstName.contains("score")) {
                    scoresIdx = first;
                    classesIdx = second;
                } else if (secondName.contains("score")) {
                    scoresIdx = second;
                    classesIdx = first;
                } else if (boxesIdx == 1 && numIdx == 2) {
                    // Verified from Model Info: 0=:1(classes), 1=:3(boxes), 2=:0(num), 3=:2(scores)
                    classesIdx = 0;
                    scoresIdx = 3;
                } else {
                    classesIdx = first;
                    scoresIdx = second;
                }
            }

            sb.append(String.format("[B=%d,C=%d,S=%d,N=%d]", boxesIdx, classesIdx, scoresIdx, numIdx));
            tensorDebugInfo = sb.toString();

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

        Imgproc.resize(frame, resizedMat, new Size(INPUT_SIZE, INPUT_SIZE));
        Imgproc.cvtColor(resizedMat, rgbMat, Imgproc.COLOR_RGBA2RGB);
        rgbMat.get(0, 0, rgbBytes);

        inputBuffer.rewind();
        if (inputDataType == DataType.INT8) {
            // Convert uint8 [0..255] to signed int8 [-128..127]
            for (int i = 0; i < rgbBytes.length; i++) {
                inputBuffer.put((byte) ((rgbBytes[i] & 0xFF) - 128));
            }
        } else {
            inputBuffer.put(rgbBytes);
        }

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

        rawOutputDebug = String.format(
                "num=%.1f | [0] c=%.2f s=%.2f box=[%.2f,%.2f,%.2f,%.2f]",
                num[0], classes[0][0], scores[0][0],
                boxes[0][0][0], boxes[0][0][1], boxes[0][0][2], boxes[0][0][3]
        );

        List<Detection> results = new ArrayList<>();
        int validCount = Math.max(0, Math.min(MAX_DETECTIONS, Math.round(num[0])));

        for (int i = 0; i < validCount; i++) {
            float score = scores[0][i];
            int classId = Math.round(classes[0][i]);

            // Class 0 is background; valid game pieces are 1 (yellow_pollen), 2 (red_nectar), 3 (blue_nectar)
            if (score >= minConfidence && score <= 1.0f && classId >= 1 && classId < LABELS.length) {
                float top = boxes[0][i][0] * frameH;
                float left = boxes[0][i][1] * frameW;
                float bottom = boxes[0][i][2] * frameH;
                float right = boxes[0][i][3] * frameW;

                // Ignore degenerate zero-area boxes
                if (right > left && bottom > top) {
                    results.add(new Detection(classId, LABELS[classId], score, new RectF(left, top, right, bottom)));
                }
            }
        }

        latestDetections = results;
        return results;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        for (Detection det : latestDetections) {
            if (det.classId != 1) { // 1 = yellow_pollen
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
            if (det.classId == 1) { // 1 = yellow_pollen
                pollenOnly.add(det);
            }
        }
        return pollenOnly;
    }

    public String getTensorDebugInfo() {
        return tensorDebugInfo;
    }

    public String getRawOutputDebug() {
        return rawOutputDebug;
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