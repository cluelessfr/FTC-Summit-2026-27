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
import java.util.List;

public class RepLiteDetProcessor implements VisionProcessor {

    public static class Detection {
        public final String label;
        public final float confidence;
        public final RectF box; // In camera pixel coordinates

        public Detection(String label, float confidence, RectF box) {
            this.label = label;
            this.confidence = confidence;
            this.box = box;
        }
    }

    // Must match the exact filename inside TeamCode/src/main/assets/
    private static final String MODEL_FILE = "replitedet_s0p5_int8.tflite";
    private static final int INPUT_SIZE = 320;
    private static final String[] LABELS = {"Pollen", "RedNectar", "BlueNectar"};

    private final float minConfidence;
    private Interpreter interpreter;
    private ByteBuffer inputBuffer;
    private DataType inputType;
    private float inputScale = 1.0f;
    private int inputZeroPoint = 0;

    private final Mat resizedMat = new Mat();
    private final Mat rgbMat = new Mat();
    private byte[] rgbBytes;

    private volatile List<Detection> latestDetections = new ArrayList<>();
    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();

    public RepLiteDetProcessor(float minConfidence) {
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

            Tensor inputTensor = interpreter.getInputTensor(0);
            inputType = inputTensor.dataType();
            inputScale = inputTensor.quantizationParams().getScale();
            inputZeroPoint = inputTensor.quantizationParams().getZeroPoint();

            int bytesPerChannel = (inputType == DataType.FLOAT32) ? 4 : 1;
            inputBuffer = ByteBuffer.allocateDirect(INPUT_SIZE * INPUT_SIZE * 3 * bytesPerChannel);
            inputBuffer.order(ByteOrder.nativeOrder());
            rgbBytes = new byte[INPUT_SIZE * INPUT_SIZE * 3];

        } catch (IOException e) {
            throw new RuntimeException("Failed to load TFLite model: " + MODEL_FILE, e);
        }
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (interpreter == null) {
            return null;
        }

        int frameW = frame.cols();
        int frameH = frame.rows();

        // Resize to 320x320 and convert RGBA -> RGB
        Imgproc.resize(frame, resizedMat, new Size(INPUT_SIZE, INPUT_SIZE));
        Imgproc.cvtColor(resizedMat, rgbMat, Imgproc.COLOR_RGBA2RGB);
        rgbMat.get(0, 0, rgbBytes);

        inputBuffer.rewind();
        if (inputType == DataType.UINT8) {
            inputBuffer.put(rgbBytes);
        } else if (inputType == DataType.INT8) {
            for (byte b : rgbBytes) {
                int unsigned = b & 0xFF;
                int quantized = Math.round((unsigned / 255.0f) / inputScale) + inputZeroPoint;
                inputBuffer.put((byte) Math.max(-128, Math.min(127, quantized)));
            }
        } else {
            for (byte b : rgbBytes) {
                inputBuffer.putFloat((b & 0xFF) / 255.0f);
            }
        }

        List<Detection> results = new ArrayList<>();

        // Handle single output tensor matching model shape [1, 20]
        Tensor outputTensor = interpreter.getOutputTensor(0);
        int[] outputShape = outputTensor.shape();

        if (outputShape.length == 2) {
            int batchSize = outputShape[0];
            int features = outputShape[1];

            float[][] outputBuffer = new float[batchSize][features];
            interpreter.run(inputBuffer, outputBuffer);

            // Parsing stride for 5 features per detection box (top, left, bottom, right, score)
            int stride = 5;
            for (int i = 0; i + stride - 1 < features; i += stride) {
                float top = outputBuffer[0][i] * frameH;
                float left = outputBuffer[0][i + 1] * frameW;
                float bottom = outputBuffer[0][i + 2] * frameH;
                float right = outputBuffer[0][i + 3] * frameW;
                float score = outputBuffer[0][i + 4];

                if (score >= minConfidence) {
                    results.add(new Detection("Pollen", score, new RectF(left, top, right, bottom)));
                }
            }

            // Fallback: If output represents direct score values across features
            if (results.isEmpty() && features <= 20) {
                for (int i = 0; i < features; i++) {
                    float score = outputBuffer[0][i];
                    if (score >= minConfidence && i < LABELS.length) {
                        results.add(new Detection(LABELS[i], score, new RectF(100, 100, 200, 200)));
                    }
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
            if (!"Pollen".equals(det.label)) {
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
                    String.format("%s %.0f%%", det.label, det.confidence * 100),
                    scaled.left,
                    Math.max(30, scaled.top - 8),
                    textPaint
            );
        }
    }

    public List<Detection> getPollenDetections() {
        List<Detection> pollenOnly = new ArrayList<>();
        for (Detection det : latestDetections) {
            if ("Pollen".equals(det.label)) {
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