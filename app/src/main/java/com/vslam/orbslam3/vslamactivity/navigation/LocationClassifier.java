package com.vslam.orbslam3.vslamactivity.navigation;

import android.content.Context;
import android.content.res.AssetFileDescriptor;
import android.graphics.Bitmap;

import org.tensorflow.lite.Interpreter;

import java.io.BufferedReader;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.MappedByteBuffer;
import java.nio.channels.FileChannel;
import java.util.ArrayList;
import java.util.List;

public class LocationClassifier {

    private static final int IMG_SIZE = 224;
    private static final String MODEL_FILE = "floor3_model.tflite";
    private static final String LABELS_FILE = "labels.txt";

    private Interpreter interpreter;
    private List<String> labels;

    public LocationClassifier(Context context) throws IOException {
        interpreter = new Interpreter(loadModelFile(context));
        labels = loadLabels(context);
    }

    private MappedByteBuffer loadModelFile(Context context) throws IOException {
        AssetFileDescriptor fileDescriptor = context.getAssets().openFd(MODEL_FILE);
        FileInputStream inputStream = new FileInputStream(fileDescriptor.getFileDescriptor());
        FileChannel fileChannel = inputStream.getChannel();
        long startOffset = fileDescriptor.getStartOffset();
        long declaredLength = fileDescriptor.getDeclaredLength();
        return fileChannel.map(FileChannel.MapMode.READ_ONLY, startOffset, declaredLength);
    }

    private List<String> loadLabels(Context context) throws IOException {
        List<String> result = new ArrayList<>();
        InputStream is = context.getAssets().open(LABELS_FILE);
        BufferedReader reader = new BufferedReader(new InputStreamReader(is));
        String line;
        while ((line = reader.readLine()) != null) {
            line = line.trim();
            if (!line.isEmpty()) {
                result.add(line);
            }
        }
        reader.close();
        return result;
    }

    /**
     * Classify a bitmap and return the predicted node ID (e.g. "B3N")
     * along with the confidence score.
     */
    public Result classify(Bitmap bitmap) {
        Bitmap resized = Bitmap.createScaledBitmap(bitmap, IMG_SIZE, IMG_SIZE, true);

        ByteBuffer input = ByteBuffer.allocateDirect(4 * IMG_SIZE * IMG_SIZE * 3);
        input.order(ByteOrder.nativeOrder());

        int[] pixels = new int[IMG_SIZE * IMG_SIZE];
        resized.getPixels(pixels, 0, IMG_SIZE, 0, 0, IMG_SIZE, IMG_SIZE);

        for (int pixel : pixels) {
            float r = ((pixel >> 16) & 0xFF) / 255.0f;
            float g = ((pixel >> 8) & 0xFF) / 255.0f;
            float b = (pixel & 0xFF) / 255.0f;
            input.putFloat(r);
            input.putFloat(g);
            input.putFloat(b);
        }

        float[][] output = new float[1][labels.size()];
        interpreter.run(input, output);

        int bestIndex = 0;
        float bestScore = output[0][0];
        for (int i = 1; i < output[0].length; i++) {
            if (output[0][i] > bestScore) {
                bestScore = output[0][i];
                bestIndex = i;
            }
        }

        return new Result(labels.get(bestIndex), bestScore);
    }

    public static class Result {
        public final String nodeId;
        public final float confidence;

        public Result(String nodeId, float confidence) {
            this.nodeId = nodeId;
            this.confidence = confidence;
        }
    }
}