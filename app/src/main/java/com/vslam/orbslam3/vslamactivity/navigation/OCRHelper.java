package com.vslam.orbslam3.vslamactivity.navigation;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.Rect;

import androidx.core.content.ContextCompat;

import com.google.mlkit.vision.common.InputImage;
import com.google.mlkit.vision.text.Text;
import com.google.mlkit.vision.text.TextRecognition;
import com.google.mlkit.vision.text.TextRecognizer;
import com.google.mlkit.vision.text.latin.TextRecognizerOptions;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Executor;

public class OCRHelper {

    public interface OcrCallback {
        void onResult(String text);
    }

    public interface OcrPositionsCallback {
        void onResult(List<TextBlockResult> blocks, int frameWidth, int frameHeight);
    }

    /**
     * A single recognized text block along with its center position in the
     * camera frame -- used to tell whether a matched sign was in the LEFT
     * or RIGHT half of the frame at the moment it was read, which gives an
     * immediate (if coarse) sense of which way the camera needs to turn
     * relative to the sign, without needing any walking movement first.
     */
    public static class TextBlockResult {
        public final String text;
        public final float centerX;
        public final float centerY;

        public TextBlockResult(String text, float centerX, float centerY) {
            this.text = text;
            this.centerX = centerX;
            this.centerY = centerY;
        }
    }

    private TextRecognizer recognizer;
    private Executor mainExecutor;

    public OCRHelper(Context context) {
        recognizer = TextRecognition.getClient(TextRecognizerOptions.DEFAULT_OPTIONS);
        mainExecutor = ContextCompat.getMainExecutor(context);
    }

    /**
     * Runs OCR asynchronously — does NOT block the calling thread (safe to call
     * from the camera frame callback without stalling SLAM tracking).
     * Callback is invoked on the main thread with recognized text
     * (uppercase, spaces/newlines stripped), or "" on failure.
     */
    public void recognizeAsync(Bitmap bitmap, OcrCallback callback) {
        InputImage image = InputImage.fromBitmap(bitmap, 0);
        recognizer.process(image)
                .addOnSuccessListener(mainExecutor, result ->
                        callback.onResult(result.getText().toUpperCase().replace(" ", "").replace("\n", "")))
                .addOnFailureListener(mainExecutor, e -> callback.onResult(""));
    }

    /**
     * Same recognition as recognizeAsync, but also reports WHERE in the
     * frame each text block was found (its horizontal center), plus the
     * frame's full width/height so the caller can tell whether a block was
     * in the left half or right half of frame. Used only at start-location
     * detection time, to give an immediate coarse turn instruction before
     * any walking has happened (see VslamActivity.computeInitialTurnHint()).
     */
    public void recognizeWithPositionsAsync(Bitmap bitmap, OcrPositionsCallback callback) {
        int frameWidth = bitmap.getWidth();
        int frameHeight = bitmap.getHeight();
        InputImage image = InputImage.fromBitmap(bitmap, 0);
        recognizer.process(image)
                .addOnSuccessListener(mainExecutor, result -> {
                    List<TextBlockResult> blocks = new ArrayList<>();
                    for (Text.TextBlock block : result.getTextBlocks()) {
                        Rect box = block.getBoundingBox();
                        if (box == null) continue;
                        String blockText = block.getText();
                        if (blockText == null) continue;
                        blocks.add(new TextBlockResult(
                                blockText.toUpperCase().replace(" ", "").replace("\n", ""),
                                box.exactCenterX(),
                                box.exactCenterY()
                        ));
                    }
                    callback.onResult(blocks, frameWidth, frameHeight);
                })
                .addOnFailureListener(mainExecutor, e -> callback.onResult(new ArrayList<>(), frameWidth, frameHeight));
    }
}