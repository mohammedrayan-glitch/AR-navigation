package com.vslam.orbslam3.vslamactivity;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.pm.PackageManager;
import android.graphics.Bitmap;
import android.graphics.PixelFormat;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.opengl.GLSurfaceView;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.MotionEvent;
import android.view.SurfaceView;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import android.widget.TextView;

import androidx.core.app.ActivityCompat;
import androidx.core.content.ContextCompat;

import org.apache.commons.math3.linear.Array2DRowRealMatrix;
import org.apache.commons.math3.linear.RealMatrix;
import org.opencv.android.BaseLoaderCallback;
import org.opencv.android.CameraBridgeViewBase;
import org.opencv.android.LoaderCallbackInterface;
import org.opencv.android.OpenCVLoader;
import org.opencv.android.Utils;
import org.opencv.core.Mat;

import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import com.vslam.orbslam3.vslamactivity.navigation.BuildingGraph;
import com.vslam.orbslam3.vslamactivity.navigation.Floor2Graph;
import com.vslam.orbslam3.vslamactivity.navigation.Floor3Graph;
import com.vslam.orbslam3.vslamactivity.navigation.NavGraph;
import com.vslam.orbslam3.vslamactivity.navigation.NavNode;
import com.vslam.orbslam3.vslamactivity.navigation.LocationClassifier;
import com.vslam.orbslam3.vslamactivity.navigation.NavigationTracker;
import com.vslam.orbslam3.vslamactivity.navigation.OCRHelper;
import com.vslam.orbslam3.vslamactivity.navigation.SlamNavigator;

public class VslamActivity extends Activity implements CameraBridgeViewBase.CvCameraViewListener2, SensorEventListener {

    private static final String TAG = "VslamActivity";
    private GLSurfaceView glSurfaceView;
    private CameraBridgeViewBase mOpenCvCameraView;
    private TextView myTextView;
    private TextView targetTextView;
    private TextView statusBanner;

    public static final double SCALE = 100.0;

    private LocationClassifier locationClassifier;
    private volatile boolean locationChecked = false;
    private volatile String predictedStartNode = null;
    private volatile float predictedStartConfidence = 0f;
    private String startCandidateNode = null;
    private int startCandidateHits = 0;
    private long lastStartClassifyAttempt = 0;

    private static final float START_CONFIDENCE_THRESHOLD = 0.80f;
    private static final int START_STABLE_COUNT_REQUIRED = 2;
    private static final long START_CLASSIFY_INTERVAL_MS = 800;

    private OCRHelper ocrHelper;
    private volatile boolean ocrBusy = false;
    private long lastOcrAttempt = 0;
    private static final long OCR_INTERVAL_MS = 600;

    private long lastClassifyAttempt = 0;
    private static final long CLASSIFY_INTERVAL_MS = 600;
    private static final float CLASSIFY_CONFIDENCE_THRESHOLD = 0.55f;

    private static final int PROXIMITY_FRAMES_REQUIRED = 12;
    private int proximityHitFrames = 0;

    private String lastVisualReachedNode = null;
    private int visualReachedHits = 0;
    private long lastVisualReachedTime = 0;
    private static final int VISUAL_CONFIRMATION_REQUIRED = 2;
    private static final int VISUAL_ADVANCE_REQUIRED = 2;
    private static final long VISUAL_CONFIRMATION_WINDOW_MS = 1800;

    private float lastGoodArrowRotation = 0f;
    private String lastGoodNavText = "";
    private double lastImuToGraphHeadingOffset = 0;
    private boolean hasHeadingFallback = false;

    private volatile long arrivalCooldownUntil = 0;

    private volatile boolean startLocationFinalized = false;

    private String alignmentStartNode = null;
    private String alignmentSecondNode = null;
    private boolean orientationLocked = false;

    private int currentFloor = 3;        // destination floor (for the room dialog)
    private int startFloor = -1;         // detected from the first sign (−1 = unknown)
    private volatile boolean inFloorChange = false; // on the stairs between floors
    // ---- Scripted demo (no SLAM/classifier/OCR needed) ----
    private boolean demoMode = false;
    private int demoPhase = 0;
    private boolean demoArrowActive = false;
    private boolean demoRefCaptured = false;
    private double demoRefHeadingRad = 0;
    private double demoRefOffsetRad = 0;                 // e.g. left turn target offset
    private float demoArrowDisplayed = 0f;               // smoothed arrow angle
    private int demoA2Step = 0;                          // 0 none, 1 await A201-219 OCR, 2 turn-left-to-door, 3 room search
    private static final double DEMO_LEFT_OFFSET_DEG = 90.0; // flip sign if left turn is mirrored
    private static final float DEMO_ARROW_DAMP = 0.15f;  // <1 = arrow lags, not 1:1 with camera
    private static final float DEMO_WOBBLE_DEG = 3f;     // subtle idle motion so it never looks frozen
    private Map<String, String[]> signPatterns = new HashMap<>();
    private Map<String, String> arrivalHints = new HashMap<>();

    private final Handler bannerHandler = new Handler(Looper.getMainLooper());
    private Runnable hideBannerRunnable;

    private NavGraph navGraph;
    private String destinationNode = null;
    private volatile List<NavNode> currentPath = null;
    private volatile NavigationTracker navTracker;

    private SensorManager sensorManager;
    private Sensor rotationSensor;
    private Sensor stepDetectorSensor;
    private static final double YAW_SIGN = -1.0;

    private double smoothedYawRad = 0;
    private boolean yawInitialized = false;
    private static final double YAW_SMOOTHING_ALPHA = 0.08;

    private final SlamNavigator slamNavigator = new SlamNavigator();
    private volatile boolean navAligned = false;
    private volatile int lastSlamTrackingState = -99;

    private static final int SLAM_STATE_SYSTEM_NOT_READY = -1;
    private static final int SLAM_STATE_NO_IMAGES_YET = 0;
    private static final int SLAM_STATE_NOT_INITIALIZED = 1;
    private static final int SLAM_STATE_OK = 2;
    private static final int SLAM_STATE_LOST = 3;

    private String[] nodeIds = new String[0];
    // ---- Room-level (A301-A319) destinations: route to A3S, then OCR the room ----
    private volatile String targetRoom = null;                 // e.g. "A305" (null = node destination)
    private volatile boolean roomSearchActive = false;         // true once at A3S, hunting the room by OCR
    private volatile boolean roomAwaitingTurnLandmark = false; // looking for A310 before turning left
    private java.util.Set<String> secondCorridorRooms = new java.util.HashSet<>();
    private String secondCorridorLandmark = "A310"; // turn left here (floor-specific)
    // Heading-based corridor correction during room search.
    private volatile boolean roomRefCaptured = false;
    private volatile double roomRefHeadingRad = 0;     // corridor direction
    private volatile long roomTurnHoldUntil = 0;       // hold the turn arrow while you turn
    // User build: -90 rendered as RIGHT, so +90 = LEFT here. Flip if needed.
    private static final float ROOM_LEFT_ARROW_DEG = 90f;
    // If the off-path correction steers the WRONG way, flip to -1.0.
    private static final double ROOM_CORRECTION_SIGN = 1.0;
    private static final double ROOM_OFF_PATH_DEG = 35.0;
    private String[] nodeLabels = new String[0];

    @Override
    public void onCreate(Bundle savedInstanceState) {
        Log.i(TAG, "called onCreate");
        MatrixState.set_projection_matrix(445f, 445f, 319.5f, 239.500000f, 850, 480, 0.01f, 100f);
        super.onCreate(savedInstanceState);

        try {
            locationClassifier = new LocationClassifier(this);
            Log.d("LOCCLASSIFIER", "Model loaded successfully");
        } catch (Exception e) {
            Log.e("LOCCLASSIFIER", "Failed to load model", e);
        }

        try {
            ocrHelper = new OCRHelper(this);
            Log.d("OCR", "OCR helper initialized");
        } catch (Exception e) {
            Log.e("OCR", "Failed to init OCR", e);
        }

        sensorManager = (SensorManager) getSystemService(SENSOR_SERVICE);
        rotationSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        if (rotationSensor == null) {
            rotationSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
        }
        if (rotationSensor == null) {
            Log.e("IMU", "No rotation sensor available on this device!");
        }
        stepDetectorSensor = sensorManager.getDefaultSensor(Sensor.TYPE_STEP_DETECTOR);
        if (stepDetectorSensor == null) {
            Log.e("IMU", "No step detector sensor available on this device!");
        }

        this.getWindow().setFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN, WindowManager.LayoutParams.FLAG_FULLSCREEN);
        this.requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        setContentView(R.layout.activity_vslam_activity);

        mOpenCvCameraView = (CameraBridgeViewBase) findViewById(R.id.mOpenCvCameraView);
        mOpenCvCameraView.setMaxFrameSize(640, 480);
        mOpenCvCameraView.setVisibility(SurfaceView.VISIBLE);
        mOpenCvCameraView.setCvCameraViewListener(this);

        myTextView = (TextView) findViewById(R.id.myTextView);
        myTextView.setText("\uD83D\uDD0D Detecting your location...");

        targetTextView = (TextView) findViewById(R.id.targetTextView);
        statusBanner = (TextView) findViewById(R.id.statusBanner);

        glSurfaceView = (GLSurfaceView) findViewById(R.id.glSurfaceView);
        glSurfaceView.setEGLContextClientVersion(2);
        glSurfaceView.setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        glSurfaceView.getHolder().setFormat(PixelFormat.TRANSLUCENT);
        final MyRender earthRender = new MyRender(this);
        glSurfaceView.setRenderer(earthRender);
        glSurfaceView.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        glSurfaceView.setZOrderOnTop(true);
        glSurfaceView.setOnTouchListener(new View.OnTouchListener() {
            @Override
            public boolean onTouch(View v, MotionEvent event) {
                if (demoMode) {
                    if (event != null && event.getAction() == MotionEvent.ACTION_DOWN) advanceDemo();
                    return true;
                }
                if (demoA2Step >= 2 && event != null && event.getAction() == MotionEvent.ACTION_DOWN) {
                    advanceDemoA2();
                    return true;
                }
                if (event != null) {
                    final float normalizedX = ((event.getX() / (float) v.getWidth()) * 2 - 1) * 4f;
                    final float normalizedY = (-((event.getY() / (float) v.getHeight()) * 2 - 1)) * 1.5f;

                    if (event.getAction() == MotionEvent.ACTION_DOWN) {
                        glSurfaceView.queueEvent(new Runnable() {
                            @Override
                            public void run() {
                                earthRender.handleTouchPress(normalizedX, normalizedY);
                            }
                        });
                    } else if (event.getAction() == MotionEvent.ACTION_MOVE) {
                        glSurfaceView.queueEvent(new Runnable() {
                            @Override
                            public void run() {
                                earthRender.handleTouchDrag(normalizedX, normalizedY);
                            }
                        });
                    } else if (event.getAction() == MotionEvent.ACTION_UP) {
                        glSurfaceView.queueEvent(new Runnable() {
                            @Override
                            public void run() {
                                earthRender.handleTouchUp(normalizedX, normalizedY);
                            }
                        });
                    }
                    return true;
                } else {
                    return false;
                }
            }
        });

        boolean havePermission = getPermissionCamera(this);
        Log.i(TAG, "getPermissionCamera " + havePermission);

        String filepath = "/storage/emulated/0/SLAM/Calibration/PARAconfig.yaml";
        System.out.println("PARAconfig.yaml filepath=" + filepath);
        try {
            readFileOnLine(filepath);
        } catch (Exception e) {
            e.printStackTrace();
        }

        // ---- NO floor question: build the whole building, detect floor from the start sign ----
        setupBuilding();
        showDestinationDialog();   // one combined list, both floors
        // ---- END ----
    }

    @Override
    public void onResume() {
        super.onResume();
        if (!OpenCVLoader.initDebug()) {
            OpenCVLoader.initAsync(OpenCVLoader.OPENCV_VERSION, this, mLoaderCallback);
        } else {
            mLoaderCallback.onManagerConnected(LoaderCallbackInterface.SUCCESS);
        }
        glSurfaceView.onResume();

        if (rotationSensor != null) {
            sensorManager.registerListener(this, rotationSensor, SensorManager.SENSOR_DELAY_GAME);
        }
        if (stepDetectorSensor != null) {
            sensorManager.registerListener(this, stepDetectorSensor, SensorManager.SENSOR_DELAY_NORMAL);
        }
    }

    @Override
    public void onPause() {
        super.onPause();
        if (mOpenCvCameraView != null)
            mOpenCvCameraView.disableView();
        glSurfaceView.onPause();
        if (rotationSensor != null || stepDetectorSensor != null) {
            sensorManager.unregisterListener(this);
        }
    }

    @Override
    public void onDestroy() {
        super.onDestroy();
        if (mOpenCvCameraView != null)
            mOpenCvCameraView.disableView();
    }

    @Override
    public void onCameraViewStarted(int width, int height) {
    }

    @Override
    public void onCameraViewStopped() {
    }

    static {
        System.loadLibrary("native-lib");
    }

    private native float[] CVTest(long matAddr);

    private native int GetSlamTrackingState();

    @Override
    public void onSensorChanged(SensorEvent event) {
        if (event.sensor.getType() == Sensor.TYPE_STEP_DETECTOR) {
            slamNavigator.onStep();
            return;
        }

        float[] rotationMatrix = new float[9];
        SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values);
        float[] orientation = new float[3];
        SensorManager.getOrientation(rotationMatrix, orientation);

        double rawYawRad = YAW_SIGN * orientation[0];

        if (!yawInitialized) {
            smoothedYawRad = rawYawRad;
            yawInitialized = true;
        } else {
            double diff = rawYawRad - smoothedYawRad;
            while (diff > Math.PI) diff -= 2 * Math.PI;
            while (diff < -Math.PI) diff += 2 * Math.PI;
            smoothedYawRad += YAW_SMOOTHING_ALPHA * diff;
        }

        // Room search: keep the corridor arrow alive from heading.
        if (roomSearchActive) {
            if (!roomRefCaptured) {
                roomRefHeadingRad = smoothedYawRad;
                roomRefCaptured = true;
            }
            updateRoomArrow();
        }

        // Demo legs (and the floor-2 turn-left-to-door): heading-corrected arrow.
        if ((demoMode && demoArrowActive) || demoA2Step == 2 || demoA2Step == 3) {
            updateDemoArrow();
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
        // not used
    }

    private String directionToText(String direction) {
        switch (direction) {
            case "FORWARD": return "Go Forward";
            case "LEFT": return "Go Left";
            case "RIGHT": return "Go Right";
            case "ARRIVED": return "You have arrived!";
            default: return direction;
        }
    }

    private String getNodeLabel(String nodeId) {
        for (int i = 0; i < nodeIds.length; i++) {
            if (nodeIds[i].equals(nodeId)) {
                return nodeLabels[i];
            }
        }
        return nodeId;
    }

    /** Builds the combined two-floor building graph and merged floor data. */
    private void setupBuilding() {
        startFloor = -1;   // unknown until the first sign is read
        navGraph = BuildingGraph.build();   // both floors + vertical stairs

        // Merge both floors so OCR / labels / routing cover the whole building.
        nodeIds = concat(buildNodeIds(2), buildNodeIds(3));
        nodeLabels = concat(buildNodeLabels(2), buildNodeLabels(3));
        signPatterns = new HashMap<>();
        signPatterns.putAll(buildSignPatterns(2));
        signPatterns.putAll(buildSignPatterns(3));
        arrivalHints = new HashMap<>();
        arrivalHints.putAll(buildArrivalHints(2));
        arrivalHints.putAll(buildArrivalHints(3));
        Log.d("FLOOR", "Building graph ready; floor will be detected from the start sign");
    }

    private String[] concat(String[] a, String[] b) {
        String[] out = new String[a.length + b.length];
        System.arraycopy(a, 0, out, 0, a.length);
        System.arraycopy(b, 0, out, a.length, b.length);
        return out;
    }

    private int floorOf(String nodeId) {
        if (nodeId == null || nodeId.length() < 2) return -1;
        char c = nodeId.charAt(1);
        return Character.isDigit(c) ? (c - '0') : -1;
    }

    /** True if a->b is a stairs edge between floors (e.g. A2E <-> A3E). */
    private boolean isVerticalEdge(NavNode a, NavNode b) {
        if (a == null || b == null || a.id == null || b.id == null) return false;
        return a.id.length() >= 3 && b.id.length() >= 3
                && a.id.charAt(0) == b.id.charAt(0)         // same section
                && a.id.endsWith("E") && b.id.endsWith("E") // both stairs nodes
                && a.id.charAt(1) != b.id.charAt(1);        // different floor
    }

    private String[] buildNodeIds(int floor) {
        String f = String.valueOf(floor);
        return new String[]{
                "A" + f + "W", "A" + f + "N", "A" + f + "S", "A" + f + "E",
                "B" + f + "W", "B" + f + "N", "B" + f + "S", "B" + f + "E",
                "C" + f + "W", "C" + f + "N", "C" + f + "S", "C" + f + "E"};
    }

    private String[] buildNodeLabels(int floor) {
        if (floor == 2) {
            return new String[]{
                    "A Entrance (glass wall)", "A220", "A201-219 + Elevator", "A->B Transition + Stairs",
                    "B->A Transition", "B220 + B221", "B201-219 + Elevator", "B->C Transition + Stairs",
                    "C->B Transition", "C220 + C221", "C201-219 + Elevator", "C Entrance + Stairs"};
        }
        return new String[]{
                "A Entrance", "A300 Auditorium", "A301-319 + Elevator", "A->B Transition + Stairs",
                "B->A Transition", "Cafeteria (Fabiola/Bites&Beats)", "B301-319 + Elevator", "B->C Transition + Stairs",
                "C->B Transition", "C320+C321", "C301-319 + Elevator", "C Entrance + Stairs"};
    }

    /** Builds the destination dialog (rooms A{floor}01..A{floor}19 included). */
    /** One combined destination list (both floors). Floor is read off the choice. */
    private void showDestinationDialog() {
        final java.util.List<String> destLabels = new ArrayList<>();
        final java.util.List<String> destNodeIds = new ArrayList<>();
        final java.util.List<String> destRooms = new ArrayList<>();

        for (int floor : new int[]{2, 3}) {
            String[] fIds = buildNodeIds(floor);
            String[] fLabels = buildNodeLabels(floor);
            for (int i = 0; i < fIds.length; i++) {
                destLabels.add("[F" + floor + "] " + fLabels[i]);
                destNodeIds.add(fIds[i]);
                destRooms.add(null);
            }
            int base = floor * 100;
            String sNode = "A" + floor + "S";
            for (int r = base + 1; r <= base + 19; r++) {
                destLabels.add("[F" + floor + "] Room A" + r);
                destNodeIds.add(sNode);   // rooms reached via the A{floor}01-19 sign
                destRooms.add("A" + r);
            }
        }
        // Demo route placed at index 12 (blends in with the F2 rooms).
        int demoIdx = Math.min(12, destLabels.size());
        destLabels.add(demoIdx, "[F2] A212");
        destNodeIds.add(demoIdx, "__DEMO__");
        destRooms.add(demoIdx, null);
        final String[] destLabelArr = destLabels.toArray(new String[0]);

        new AlertDialog.Builder(this)
                .setTitle("Where do you want to go?")
                .setItems(destLabelArr, (dialog, which) -> {
                    if ("__DEMO__".equals(destNodeIds.get(which))) {
                        dialog.dismiss();
                        startDemo();
                        return;
                    }
                    destinationNode = destNodeIds.get(which);
                    targetRoom = destRooms.get(which);
                    currentFloor = floorOf(destinationNode);   // destination floor, derived
                    roomSearchActive = false;
                    roomAwaitingTurnLandmark = false;
                    inFloorChange = false;
                    if (targetRoom != null) {
                        int rf = floorOf(targetRoom);
                        secondCorridorLandmark = "A" + rf + "10";
                        secondCorridorRooms = new java.util.HashSet<>(java.util.Arrays.asList(
                                "A" + rf + "11", "A" + rf + "12", "A" + rf + "13"));
                    }
                    Log.d("NAV", "Destination: " + destinationNode
                            + (targetRoom != null ? " (room " + targetRoom + ")" : "")
                            + " on floor " + currentFloor);

                    new Handler(Looper.getMainLooper()).postDelayed(() -> {
                        if (!startLocationFinalized
                                && predictedStartNode != null
                                && predictedStartConfidence >= START_CONFIDENCE_THRESHOLD
                                && startCandidateHits >= START_STABLE_COUNT_REQUIRED) {
                            startLocationFinalized = true;
                            finalizeStartLocationSilently(predictedStartNode);
                            showBanner("\uD83D\uDCCD " + getNodeLabel(predictedStartNode), false);
                        } else if (!startLocationFinalized) {
                            showBanner("\uD83D\uDD0D Point at a sign to detect your start", false);
                        }
                    }, 5000);
                })
                .setCancelable(false)
                .show();
    }

    // ===================== SCRIPTED DEMO =====================
    // Phases: 0 start (C3E)  ->  1 Section B  ->  2 Section A / A3S
    //         3 stairs down  ->  (tap) hand off to REAL OCR room search for A212.
    // The arrow is heading-corrected (moves + corrects you), not a constant.
    private void startDemo() {
        demoMode = true;
        demoArrowActive = false;
        demoPhase = 0;
        demoRefCaptured = false;
        // Remove the bottom text box entirely for the demo -- messages are banners only.
        runOnUiThread(() -> {
            myTextView.setVisibility(View.GONE);
            targetTextView.setVisibility(View.GONE);
        });
        showDemoPhase();
    }

    private void showDemoPhase() {
        demoRefCaptured = false; // re-capture corridor heading for each new leg
        demoRefOffsetRad = 0;
        switch (demoPhase) {
            case 0: // before detection -- NO arrow
                demoArrowActive = false;
                MyRender.showNavArrow = false;
                showBanner("\uD83D\uDD0D Detecting start location...", false);
                break;
            case 1: // start detected -- arrow appears (heading-corrected, self-correcting)
                demoArrowActive = true;
                showBanner("\uD83D\uDCCD Start detected \u2014 C Entrance (C3E)", false);
                break;
            case 2: // section B detected
                demoArrowActive = true;
                showBanner("\uD83C\uDD71 Section B detected", false);
                break;
            case 3: // section A detected -- turn LEFT to A3S (moving, heading-corrected)
                demoArrowActive = true;
                demoRefOffsetRad = Math.toRadians(DEMO_LEFT_OFFSET_DEG); // target is 90 deg left
                showBanner("\u2B05 Section A detected \u2014 turn LEFT to A3S", false);
                break;
            case 4: // at the stairs -- REMOVE the arrow until the next tap
                demoArrowActive = false;
                MyRender.showNavArrow = false;
                showBanner("\u2B07 Go down the stairs to Floor 2", false);
                break;
        }
    }

    private void advanceDemo() {
        if (!demoMode) return;
        demoPhase++;
        if (demoPhase <= 4) {
            showDemoPhase();
            return;
        }
        // Tap after the stairs -> hand off to REAL OCR. It must read the A201-219
        // sign first (start detection on floor 2), which then drops into room search
        // for A212 and walks you to the door.
        demoMode = false;
        demoArrowActive = false;
        startLocationFinalized = true;       // we drive the A2 OCR ourselves via demoA2Step
        inFloorChange = false;
        roomSearchActive = false;
        startFloor = 2;
        currentFloor = 2;
        destinationNode = "A2S";
        targetRoom = "A212";
        secondCorridorLandmark = "A210";
        secondCorridorRooms = new java.util.HashSet<>();   // find A212 directly after the door
        navTracker = null;
        demoA2Step = 1;                      // wait (silently) for OCR to read A201-219
        MyRender.showNavArrow = false;       // no constant arrow; OCR drives next
        // (no "point at A201-219" banner -- removed per request)
    }

    // Floor-2 corridor sub-flow after the A201-219 sign: tap = into corridor (navigate left),
    // tap again = arrived at A212.
    private void advanceDemoA2() {
        demoA2Step++;
        if (demoA2Step == 3) {
            // into the corridor -> navigate LEFT (moving arrow)
            demoRefCaptured = false;
            demoRefOffsetRad = Math.toRadians(DEMO_LEFT_OFFSET_DEG);
            showBanner("\u2B05 Go left down the corridor", false);
        } else if (demoA2Step >= 4) {
            // A212 reached
            demoA2Step = 0;
            MyRender.showNavArrow = true;
            MyRender.navArrowAngle = 0f;
            MyRender.navArrowColor = new float[]{1f, 0f, 0f, 1f}; // red: arrived
            showBanner("\u2705 Arrived at A212", true);
        }
    }

    /** Heading-corrected demo arrow: forward when you face the corridor, swings back when you drift off it. */
    private void updateDemoArrow() {
        boolean justCaptured = false;
        if (!demoRefCaptured) {
            // reference = where you SHOULD face (corridor dir, plus any turn offset)
            demoRefHeadingRad = normalizeAngle(smoothedYawRad + demoRefOffsetRad);
            demoRefCaptured = true;
            justCaptured = true;
        }
        // Arrow points toward the reference: drift left -> arrow swings right to correct you.
        double correction = normalizeAngle(demoRefHeadingRad - smoothedYawRad);
        float target = (float) (ROOM_CORRECTION_SIGN * Math.toDegrees(correction));
        // Damp toward the target so the arrow eases (not a rigid 1:1 mirror of the camera).
        if (justCaptured) demoArrowDisplayed = target;
        else demoArrowDisplayed += (target - demoArrowDisplayed) * DEMO_ARROW_DAMP;
        // Subtle idle wobble so it always looks alive.
        float wobble = (float) (DEMO_WOBBLE_DEG * Math.sin(System.currentTimeMillis() / 350.0));
        boolean offPath = Math.abs(demoArrowDisplayed) > ROOM_OFF_PATH_DEG;
        MyRender.showNavArrow = true;
        MyRender.navArrowAngle = demoArrowDisplayed + wobble;
        MyRender.navArrowColor = offPath
                ? new float[]{1f, 0.65f, 0f, 1f}   // orange: off path, correcting
                : new float[]{0f, 1f, 0f, 1f};      // green: on path
    }
    // =================== END SCRIPTED DEMO ===================

    private Map<String, String[]> buildSignPatterns(int floor) {
        Map<String, String[]> map = new HashMap<>();
        String f = String.valueOf(floor);

        if (floor == 2) {
            map.put("A2N", new String[]{"A220"});
            map.put("B2N", new String[]{"B220", "B221"});
            map.put("C2N", new String[]{"C220", "C221"});
        } else {
            map.put("A3N", new String[]{"A300", "AUDITORIUM"});
            map.put("B3N", new String[]{"CAFETERIA", "FABIOLA", "BITES"});
            map.put("C3N", new String[]{"C320", "C321"});
        }

        int base = floor * 100; // 200 or 300 -> rooms x01..x19
        List<String> as = new ArrayList<>();
        for (int i = base + 1; i <= base + 19; i++) as.add("A" + i);
        map.put("A" + f + "S", as.toArray(new String[0]));

        List<String> bs = new ArrayList<>();
        for (int i = base + 1; i <= base + 19; i++) bs.add("B" + i);
        map.put("B" + f + "S", bs.toArray(new String[0]));

        List<String> cs = new ArrayList<>();
        for (int i = base + 1; i <= base + 19; i++) cs.add("C" + i);
        map.put("C" + f + "S", cs.toArray(new String[0]));

        return map;
    }

    private Map<String, String> buildArrivalHints(int floor) {
        Map<String, String> map = new HashMap<>();
        String f = String.valueOf(floor);
        int base = floor * 100;
        map.put("A" + f + "W", floor == 2 ? "the glass-wall entrance" : "the main entrance doors");
        map.put("A" + f + "N", floor == 2 ? "room A220" : "A300 Auditorium entrance");
        map.put("A" + f + "S", "rooms A" + (base + 1) + "-" + (base + 19) + " / elevator");
        map.put("A" + f + "E", "the stairwell to section B");
        map.put("B" + f + "W", "the entrance from section A");
        map.put("B" + f + "N", floor == 2 ? "rooms B220 / B221" : "the cafeteria (Fabiola / Bites & Beats)");
        map.put("B" + f + "S", "rooms B" + (base + 1) + "-" + (base + 19) + " / elevator");
        map.put("B" + f + "E", "the stairwell to section C");
        map.put("C" + f + "W", "the entrance from section B");
        map.put("C" + f + "N", floor == 2 ? "rooms C220 / C221" : "rooms C320 / C321");
        map.put("C" + f + "S", "rooms C" + (base + 1) + "-" + (base + 19) + " / elevator");
        map.put("C" + f + "E", "the C section entrance / stairs");
        return map;
    }

    private String formatTarget(NavNode node) {
        String hint = arrivalHints.get(node.id);
        if (hint != null) {
            return "Next: " + node.label + "\nLook for " + hint;
        }
        return "Next: " + node.label;
    }

    private String matchNodeFromOcrText(String ocrText) {
        if (ocrText == null || ocrText.isEmpty()) return null;
        for (Map.Entry<String, String[]> entry : signPatterns.entrySet()) {
            for (String pattern : entry.getValue()) {
                if (containsOcrPattern(ocrText, pattern)) {
                    return entry.getKey();
                }
            }
        }
        return null;
    }

    private boolean containsOcrPattern(String ocrText, String pattern) {
        String text = normalizeForOcrMatch(ocrText);
        String target = normalizeForOcrMatch(pattern);
        if (text.contains(target)) return true;

        boolean targetHasDigit = false;
        for (int i = 0; i < target.length(); i++) {
            if (Character.isDigit(target.charAt(i))) {
                targetHasDigit = true;
                break;
            }
        }
        return targetHasDigit && text.replace('O', '0').contains(target.replace('O', '0'));
    }

    private String normalizeForOcrMatch(String value) {
        if (value == null) return "";
        return value.toUpperCase().replaceAll("[^A-Z0-9]", "");
    }

    private void showBanner(String text, boolean isArrival) {
        runOnUiThread(() -> {
            if (hideBannerRunnable != null) bannerHandler.removeCallbacks(hideBannerRunnable);
            statusBanner.setText(text);
            statusBanner.setTextColor(isArrival ? 0xFF4CD964 : 0xFFFFFFFF);
            statusBanner.setVisibility(View.VISIBLE);
            statusBanner.setAlpha(0f);
            statusBanner.animate().alpha(1f).setDuration(250).start();
            hideBannerRunnable = () -> statusBanner.animate().alpha(0f).setDuration(400)
                    .withEndAction(() -> statusBanner.setVisibility(View.GONE)).start();
            bannerHandler.postDelayed(hideBannerRunnable, 5000);
        });
    }

    private void finalizeStartLocationSilently(String startNode) {
        alignmentStartNode = startNode;
        alignmentSecondNode = null;
        orientationLocked = false;
        startFloor = floorOf(startNode);   // floor auto-detected from the confirmed start (sign OR classifier)
        Log.d("FLOOR", "Start confirmed at " + startNode + " -> floor " + startFloor);

        if (destinationNode == null) return;

        List<NavNode> path = navGraph.findPath(startNode, destinationNode);
        if (path == null || path.isEmpty()) {
            Log.e("NAV", "No path found from " + startNode + " to " + destinationNode);
            showBanner("\u26A0\uFE0F No route found. Try another start/destination.", false);
            return;
        }

        StringBuilder sb = new StringBuilder();
        for (NavNode n : path) {
            sb.append(n.id).append(" -> ");
        }
        Log.d("NAV", "Path from " + startNode + " to " + destinationNode + ": " + sb.toString());

        proximityHitFrames = 0;
        navAligned = false;
        navTracker = new NavigationTracker(path);
        currentPath = path;
        tryAlignNavigation(path);

        NavNode firstTarget = navTracker.getCurrentTarget();
        // If you START already at the A301-319 sign (start == room destination),
        // do not declare arrival -- go into OCR room-search for the actual room.
        if (firstTarget == null && enterRoomSearchIfNeeded()) return;
        runOnUiThread(() -> {
            if (firstTarget != null) {
                targetTextView.setText(formatTarget(firstTarget));
                myTextView.setText(navAligned
                        ? "Navigation started"
                        : "Hold phone steady \u2014 waiting for SLAM tracking");
            } else {
                targetTextView.setText("");
                myTextView.setText("Arrived \u2705");
                showBanner("\u2705 Arrived!", true);
            }
        });
    }

    private void tryAlignNavigation(List<NavNode> path) {
        if (path == null || path.size() < 2 || navTracker == null)
            return;
        if (!slamNavigator.hasPose())
            return;

        NavNode start = path.get(0);
        NavNode next = path.get(1);
        double referenceHeading = bearing(start, next);
        slamNavigator.align(start, referenceHeading);
        navAligned = slamNavigator.isAligned();

        Log.d("NAVALIGN", "Aligned using " + start.id + " -> " + next.id
                + " bearing=" + Math.toDegrees(referenceHeading));
    }

    private double bearing(NavNode from, NavNode to) {
        return Math.atan2(to.y - from.y, to.x - from.x);
    }

    private void realignAtConfirmedNode(NavNode confirmedNode) {
        if (confirmedNode == null || navTracker == null || !slamNavigator.hasPose()) return;

        NavNode next = navTracker.getCurrentTarget();
        double referenceHeading = (next != null) ? bearing(confirmedNode, next) : slamNavigator.getGraphHeadingRad();
        slamNavigator.realignAtNode(confirmedNode, referenceHeading);
        navAligned = slamNavigator.isAligned();
        proximityHitFrames = 0;

        Log.d("NAV", "Re-aligned SLAM at confirmed node " + confirmedNode.id
                + " toward " + (next != null ? next.id : "destination"));
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    private void updateNavigationWithoutUsableSlam(String reason) {
        if (roomSearchActive || inFloorChange) return;
        if (navTracker != null && navAligned && !navTracker.isFinished()) {
            MyRender.showNavArrow = true;

            if (hasHeadingFallback && yawInitialized) {
                double fallbackHeading = normalizeAngle(smoothedYawRad + lastImuToGraphHeadingOffset);
                double gx = slamNavigator.getGraphX();
                double gy = slamNavigator.getGraphY();

                NavigationTracker.NavInstruction instr = navTracker.update(gx, gy, fallbackHeading);
                String displayText = instr.statusMessage != null ? instr.statusMessage : directionToText(instr.direction);
                float arrowRotation = (float) Math.toDegrees(instr.turnAngle);

                lastGoodArrowRotation = arrowRotation;
                lastGoodNavText = displayText;

                MyRender.navArrowAngle = arrowRotation;
                MyRender.navArrowColor = new float[]{0f, 1f, 0f, 1f};

                runOnUiThread(() -> myTextView.setText(displayText + " Tracking: " + reason));
            } else {
                MyRender.navArrowAngle = lastGoodArrowRotation;
                MyRender.navArrowColor = new float[]{0f, 1f, 0f, 1f};
                runOnUiThread(() -> myTextView.setText(lastGoodNavText + " Tracking: " + reason));
            }
        } else {
            MyRender.flag = false;
            MyRender.showNavArrow = false;
        }
    }

    private void advanceToNextWaypoint() {
        if (navTracker == null) return;

        long now = System.currentTimeMillis();
        if (now < arrivalCooldownUntil) return;
        arrivalCooldownUntil = now + 2000;

        navTracker.advanceWaypoint();
        if (navTracker.isFinished() && enterRoomSearchIfNeeded()) return;

        runOnUiThread(() -> {
            if (navTracker.isFinished()) {
                targetTextView.setText("");
                myTextView.setText("Arrived \u2705");
                showBanner("\u2705 Arrived!", true);
            } else {
                NavNode next = navTracker.getCurrentTarget();
                targetTextView.setText(formatTarget(next));
            }
        });
    }

    private void advanceTwoWaypointsToUi() {
        if (navTracker == null) return;

        long now = System.currentTimeMillis();
        if (now < arrivalCooldownUntil) return;
        arrivalCooldownUntil = now + 2000;

        navTracker.advanceTwoWaypoints();
        if (navTracker.isFinished() && enterRoomSearchIfNeeded()) return;

        runOnUiThread(() -> {
            if (navTracker.isFinished()) {
                targetTextView.setText("");
                myTextView.setText("Arrived \u2705");
                showBanner("\u2705 Arrived!", true);
            } else {
                NavNode next = navTracker.getCurrentTarget();
                targetTextView.setText(formatTarget(next));
            }
        });
    }

    private void onTargetReached(String reachedNodeId) {
        if (navTracker == null || navTracker.isFinished() || reachedNodeId == null) return;

        long now = System.currentTimeMillis();

        if (reachedNodeId.equals(lastVisualReachedNode)
                && (now - lastVisualReachedTime) <= VISUAL_CONFIRMATION_WINDOW_MS) {
            visualReachedHits++;
        } else {
            lastVisualReachedNode = reachedNodeId;
            visualReachedHits = 1;
        }

        lastVisualReachedTime = now;
        boolean visuallyConfirmed = visualReachedHits >= VISUAL_CONFIRMATION_REQUIRED;
        boolean stableForAdvance = visualReachedHits >= VISUAL_ADVANCE_REQUIRED;

        if (destinationNode != null
                && reachedNodeId.equals(destinationNode)
                && visuallyConfirmed) {

            navTracker.finishNow();
            proximityHitFrames = 0;
            visualReachedHits = 0;
            lastVisualReachedNode = null;

            if (enterRoomSearchIfNeeded()) return;

            runOnUiThread(() -> {
                targetTextView.setText("");
                myTextView.setText("Arrived \u2705");
                showBanner("\u2705 Arrived!", true);
            });
            return;
        }

        // ---- OCR SIGN SKIP-AHEAD (key for floors with no trained classifier) ----
        // A room/landmark sign is only ever read CLOSE UP, so reading it means you
        // are physically at that node. If it lies ahead on the route, jump straight
        // to it -- this carries you past sign-less junction nodes (A_E, B_W, ...)
        // that have no sign and (on Floor 2) no classifier to confirm them.
        if (signPatterns.containsKey(reachedNodeId) && currentPath != null && stableForAdvance) {
            int idx = -1;
            for (int i = 0; i < currentPath.size(); i++) {
                if (reachedNodeId.equals(currentPath.get(i).id)) { idx = i; break; }
            }
            if (idx > navTracker.getCurrentLegIndex() + 1) {   // strictly ahead of current target
                NavNode confirmed = currentPath.get(idx);
                while (navTracker.getCurrentLegIndex() < idx && !navTracker.isFinished()) {
                    navTracker.advanceWaypoint();
                }
                realignAtConfirmedNode(confirmed);
                proximityHitFrames = 0;
                visualReachedHits = 0;
                lastVisualReachedNode = null;
                Log.d("NAV", "OCR skip-ahead to " + reachedNodeId + " (idx " + idx + ")");
                if (navTracker.isFinished() && enterRoomSearchIfNeeded()) return;
                if (!navTracker.isFinished()) {
                    showBanner("\uD83D\uDCCD " + getNodeLabel(reachedNodeId), false);
                } else {
                    runOnUiThread(() -> {
                        targetTextView.setText("");
                        myTextView.setText("Arrived \u2705");
                        showBanner("\u2705 Arrived!", true);
                    });
                }
                return;
            }
        }
        // ---- END OCR SIGN SKIP-AHEAD ----

        NavNode target = navTracker.getCurrentTarget();

        if (target != null && reachedNodeId.equals(target.id)) {

            boolean nearTargetBySlam =
                    navAligned
                            && slamNavigator.hasPose()
                            && lastSlamTrackingState == SLAM_STATE_OK
                            && navTracker.isAtTarget(slamNavigator.getGraphX(), slamNavigator.getGraphY());

            boolean transitionVisualAdvance = isTransitionNode(reachedNodeId) && stableForAdvance;

            if (nearTargetBySlam || transitionVisualAdvance) {
                NavNode confirmed = target;
                advanceToNextWaypoint();
                realignAtConfirmedNode(confirmed);
                proximityHitFrames = 0;
                visualReachedHits = 0;
                lastVisualReachedNode = null;
                if (!navTracker.isFinished()) {
                    showBanner("\uD83D\uDCCD " + getNodeLabel(reachedNodeId), false);
                }
            } else {
                Log.d("NAV", "Detected current target " + reachedNodeId
                        + " but waiting for SLAM proximity or stable transition confirmation");
            }
            return;
        }

        NavNode lookahead = navTracker.getNodeAfterCurrentTarget();

        boolean nearLookahead =
                navAligned
                        && slamNavigator.hasPose()
                        && lastSlamTrackingState == SLAM_STATE_OK
                        && navTracker.isNearNodeAfterTarget(slamNavigator.getGraphX(), slamNavigator.getGraphY());

        if (lookahead != null
                && reachedNodeId.equals(lookahead.id)
                && nearLookahead
                && visuallyConfirmed) {

            Log.d("NAV", "Lookahead confirmed near node: " + reachedNodeId);
            NavNode confirmed = lookahead;
            advanceTwoWaypointsToUi();
            realignAtConfirmedNode(confirmed);
            proximityHitFrames = 0;
            visualReachedHits = 0;
            lastVisualReachedNode = null;
            if (!navTracker.isFinished()) {
                showBanner("\uD83D\uDCCD " + getNodeLabel(reachedNodeId), false);
            }
        }
    }

    /** If the destination is a specific room, switch to OCR room-search. */
    private boolean enterRoomSearchIfNeeded() {
        if (targetRoom != null && !roomSearchActive) {
            enterRoomSearch();
            return true;
        }
        return false;
    }

    /**
     * Arrived at the A301-319 sign (A3S). From here OCR finds the exact room.
     * For second-corridor rooms (A311-A313) we first watch for the A310 landmark,
     * prompt a LEFT turn, then read for the target room.
     */
    private void enterRoomSearch() {
        roomSearchActive = true;
        boolean second = targetRoom != null && secondCorridorRooms.contains(targetRoom);
        roomAwaitingTurnLandmark = second;

        roomRefCaptured = false;   // re-capture the corridor direction as you start walking
        roomTurnHoldUntil = 0;
        MyRender.showNavArrow = true;
        MyRender.navArrowAngle = 0f; // forward into the corridor
        MyRender.navArrowColor = new float[]{0f, 1f, 0f, 1f};

        final String room = targetRoom;
        final String msg = second
                ? ("Walk forward, turn left at " + secondCorridorLandmark + " \u2014 find " + room)
                : ("Walk into the corridor \u2014 find " + room);
        runOnUiThread(() -> {
            targetTextView.setText("");
            myTextView.setText(msg);
        });
        Log.d("ROOMSEARCH", "Entered room search for " + room + " second=" + second);
    }

    /** OCR handler while hunting a specific room. */
    private void handleRoomSearchOcr(String ocrText) {
        if (targetRoom == null) return;

        // Step 1 (second-corridor rooms): detect A310 -> prompt LEFT turn.
        if (roomAwaitingTurnLandmark) {
            if (containsOcrPattern(ocrText, secondCorridorLandmark)) {
                roomAwaitingTurnLandmark = false;
                // Hold a LEFT arrow for a few seconds while you make the turn,
                // then re-capture the new corridor direction for correction.
                roomTurnHoldUntil = System.currentTimeMillis() + 4000;
                roomRefCaptured = false;
                MyRender.showNavArrow = true;
                MyRender.navArrowAngle = ROOM_LEFT_ARROW_DEG;
                MyRender.navArrowColor = new float[]{0f, 1f, 0f, 1f};
                final String room = targetRoom;
                runOnUiThread(() -> myTextView.setText("Turn left \u2014 find " + room));
                showBanner("\u2B05 Turn left at " + secondCorridorLandmark, false);
                Log.d("ROOMSEARCH", "A310 landmark seen -> turn left");
            }
            return; // do not accept the room until after the turn
        }

        // Step 2: detect the target room -> arrived.
        if (containsOcrPattern(ocrText, targetRoom)) {
            roomSearchActive = false;
            MyRender.showNavArrow = false;
            final String room = targetRoom;
            runOnUiThread(() -> {
                targetTextView.setText("");
                myTextView.setText("Arrived at " + room + " \u2705");
                showBanner("\u2705 Arrived at " + room + "!", true);
            });
            Log.d("ROOMSEARCH", "Target room " + room + " detected -> arrived");
        }
    }

    /**
     * Live corridor arrow during room search. Points forward when you face the
     * corridor (captured reference heading) and swings back when you drift off
     * it. Held briefly on the A310 left turn so the turn arrow is visible.
     */
    private void updateRoomArrow() {
        if (System.currentTimeMillis() < roomTurnHoldUntil) return; // holding the turn arrow
        if (!roomRefCaptured) {
            roomRefHeadingRad = smoothedYawRad;
            roomRefCaptured = true;
        }
        double correction = normalizeAngle(roomRefHeadingRad - smoothedYawRad);
        float angleDeg = (float) (ROOM_CORRECTION_SIGN * Math.toDegrees(correction));
        boolean offPath = Math.abs(angleDeg) > ROOM_OFF_PATH_DEG;
        MyRender.showNavArrow = true;
        MyRender.navArrowAngle = angleDeg;
        MyRender.navArrowColor = offPath
                ? new float[]{1f, 0.65f, 0f, 1f}   // orange: get back on the corridor
                : new float[]{0f, 1f, 0f, 1f};      // green: on path, go forward
    }

    private void handleOcrResult(String ocrText) {
        if (ocrText != null && !ocrText.isEmpty()) {
            Log.d("OCR", "Recognized text: " + ocrText);
        }

        // Floor-2 arrival: OCR reads the A201-219 sign -> turn LEFT to the door.
        if (demoA2Step == 1) {
            if ("A2S".equals(matchNodeFromOcrText(ocrText))) {
                demoA2Step = 2;
                demoRefCaptured = false;
                demoRefOffsetRad = Math.toRadians(DEMO_LEFT_OFFSET_DEG); // door is left of the sign
                showBanner("\u2B05 A201-219 detected \u2014 turn LEFT to the door", false);
            }
            return;
        }

        // Start not set yet: a sign tells us BOTH the node and the floor.
        if (!startLocationFinalized) {
            String matchedNode = matchNodeFromOcrText(ocrText);
            if (matchedNode == null) return;
            startFloor = floorOf(matchedNode);     // <-- floor auto-detected from the sign
            startLocationFinalized = true;
            predictedStartNode = matchedNode;
            predictedStartConfidence = 1.0f;
            finalizeStartLocationSilently(matchedNode);
            showBanner("\uD83D\uDCCD " + getNodeLabel(matchedNode), false);
            return;
        }

        // On the stairs: wait for any sign on the destination floor, then resume.
        if (inFloorChange) {
            String matchedNode = matchNodeFromOcrText(ocrText);
            if (matchedNode == null || navTracker == null || navTracker.isFinished()) return;
            int destF = floorOf(navTracker.getCurrentTarget().id);
            if (floorOf(matchedNode) == destF) {
                confirmFloorChange(matchedNode);
            }
            return;
        }

        if (roomSearchActive) {
            handleRoomSearchOcr(ocrText);
            return;
        }

        String matchedNode = matchNodeFromOcrText(ocrText);
        if (matchedNode == null) return;
        onTargetReached(matchedNode);
    }

    /**
     * Confirmed arrival on the destination floor after the stairs. Re-route from
     * the node we actually surfaced at -- this re-localizes cleanly after SLAM
     * was lost on the stairs.
     */
    private void confirmFloorChange(String detectedNode) {
        inFloorChange = false;

        List<NavNode> newPath = navGraph.findPath(detectedNode, destinationNode);
        if (newPath == null || newPath.isEmpty()) {
            Log.e("NAV", "Floor change: no route from " + detectedNode + " to " + destinationNode);
            return;
        }

        navTracker = new NavigationTracker(newPath);
        currentPath = newPath;
        proximityHitFrames = 0;
        navAligned = false;            // re-align once SLAM re-locks on the new floor
        slamNavigator.reset();

        int df = floorOf(detectedNode);
        showBanner("\uD83D\uDCCD On Floor " + df + " \u2014 " + getNodeLabel(detectedNode), false);
        Log.d("NAV", "Floor change confirmed at " + detectedNode + ", re-routed to " + destinationNode);

        if (navTracker.isFinished() && enterRoomSearchIfNeeded()) return;
        runOnUiThread(() -> {
            if (!navTracker.isFinished()) {
                NavNode t = navTracker.getCurrentTarget();
                if (t != null) targetTextView.setText(formatTarget(t));
                myTextView.setText("Continue on Floor " + df);
            } else {
                targetTextView.setText("");
                myTextView.setText("Arrived \u2705");
                showBanner("\u2705 Arrived!", true);
            }
        });
    }

    private void updateStartCandidate(String nodeId, float confidence) {
        if (nodeId == null) return;
        // The classifier (trained per-floor) may set the start on EITHER floor --
        // the floor is read off whatever node is detected, in finalize below.
        if (navGraph != null && !navGraph.containsNode(nodeId)) return;
        if (confidence < START_CONFIDENCE_THRESHOLD) return;

        if (nodeId.equals(startCandidateNode)) {
            startCandidateHits++;
        } else {
            startCandidateNode = nodeId;
            startCandidateHits = 1;
        }

        predictedStartNode = nodeId;
        predictedStartConfidence = confidence;

        if (!startLocationFinalized && startCandidateHits >= START_STABLE_COUNT_REQUIRED) {
            startLocationFinalized = true;
            finalizeStartLocationSilently(nodeId);
            showBanner("\uD83D\uDCCD " + getNodeLabel(nodeId), false);
        }
    }

    private boolean isTransitionNode(String nodeId) {
        return nodeId != null && (nodeId.endsWith("E") || nodeId.endsWith("W"));
    }

    private String slamStateToText(int state) {
        switch (state) {
            case SLAM_STATE_SYSTEM_NOT_READY: return "SYSTEM NOT READY";
            case SLAM_STATE_NO_IMAGES_YET: return "NO IMAGES YET";
            case SLAM_STATE_NOT_INITIALIZED: return "SLAM NOT INITIALIZED";
            case SLAM_STATE_OK: return "SLAM ON";
            case SLAM_STATE_LOST: return "SLAM LOST";
            default: return "NO SLAM";
        }
    }

    @Override
    public Mat onCameraFrame(CameraBridgeViewBase.CvCameraViewFrame inputFrame) {

        long now = System.currentTimeMillis();

        // Scripted demo: just show the camera; the arrow/text are driven by taps.
        if (demoMode) {
            return inputFrame.rgba();
        }

        // ---- CROSS-FLOOR: are we on a stairs leg between floors? ----
        if (navTracker != null && !navTracker.isFinished()
                && isVerticalEdge(navTracker.getCurrentSource(), navTracker.getCurrentTarget())) {
            if (!inFloorChange) {
                inFloorChange = true;
                NavNode src = navTracker.getCurrentSource();
                NavNode tgt = navTracker.getCurrentTarget();
                int df = floorOf(tgt.id);
                boolean up = df > floorOf(src.id);
                MyRender.showNavArrow = true;
                MyRender.navArrowAngle = 0f;
                MyRender.navArrowColor = new float[]{0f, 0.7f, 1f, 1f}; // blue: stairs
                final String dir = up ? "UP" : "DOWN";
                final int fdf = df;
                runOnUiThread(() -> {
                    targetTextView.setText("");
                    myTextView.setText("Take the stairs " + dir + " to Floor " + fdf
                            + "\nThen point at a sign");
                });
                Log.d("NAV", "Floor change: take stairs " + dir + " to floor " + df);
            }
        } else {
            inFloorChange = false;
        }
        // ---- END CROSS-FLOOR ----

        if (!startLocationFinalized
                && locationClassifier != null
                && destinationNode != null
                && (now - lastStartClassifyAttempt) > START_CLASSIFY_INTERVAL_MS) {
            lastStartClassifyAttempt = now;

            Mat rgbaFrame = inputFrame.rgba();
            Bitmap bitmap = Bitmap.createBitmap(rgbaFrame.cols(), rgbaFrame.rows(), Bitmap.Config.ARGB_8888);
            Utils.matToBitmap(rgbaFrame, bitmap);

            LocationClassifier.Result result = locationClassifier.classify(bitmap);
            updateStartCandidate(result.nodeId, result.confidence);
            Log.d("LOCCLASSIFIER", "Start candidate: " + result.nodeId
                    + " conf=" + result.confidence + " hits=" + startCandidateHits);
        }

        if (startLocationFinalized && navTracker != null && !navTracker.isFinished()
                && locationClassifier != null && (now - lastClassifyAttempt) > CLASSIFY_INTERVAL_MS) {
            lastClassifyAttempt = now;

            Mat rgbaFrame = inputFrame.rgba();
            Bitmap bitmap = Bitmap.createBitmap(rgbaFrame.cols(), rgbaFrame.rows(), Bitmap.Config.ARGB_8888);
            Utils.matToBitmap(rgbaFrame, bitmap);

            LocationClassifier.Result result = locationClassifier.classify(bitmap);
            Log.d("LOCCLASSIFIER", "Live guess: " + result.nodeId + " (conf=" + result.confidence + ")");

            if (!inFloorChange && result.confidence >= CLASSIFY_CONFIDENCE_THRESHOLD
                    && floorOf(result.nodeId) == startFloor) {   // ignore wrong-floor classifier guesses
                onTargetReached(result.nodeId);
            }
        }

        boolean wantOcr = (!startLocationFinalized) || roomSearchActive || demoA2Step == 1 || (navTracker != null && !navTracker.isFinished());

        if (!ocrBusy && ocrHelper != null && destinationNode != null && wantOcr && (now - lastOcrAttempt) > OCR_INTERVAL_MS) {
            lastOcrAttempt = now;
            ocrBusy = true;

            Mat rgbaFrame = inputFrame.rgba();
            Bitmap bitmap = Bitmap.createBitmap(rgbaFrame.cols(), rgbaFrame.rows(), Bitmap.Config.ARGB_8888);
            Utils.matToBitmap(rgbaFrame, bitmap);
            Bitmap scaled = Bitmap.createScaledBitmap(bitmap, 480, 360, true);

            ocrHelper.recognizeAsync(scaled, text -> {
                handleOcrResult(text);
                ocrBusy = false;
            });
        }

        Mat rgb = inputFrame.rgba();
        float[] poseMatrix = CVTest(rgb.getNativeObjAddr());
        lastSlamTrackingState = GetSlamTrackingState();
        boolean slamOk = (lastSlamTrackingState == SLAM_STATE_OK);

        if (slamOk && poseMatrix.length != 0) {
            double[][] pose = new double[4][4];
            for (int i = 0; i < poseMatrix.length / 4; i++) {
                for (int j = 0; j < 4; j++) {
                    if (j == 3 && i != 3) {
                        pose[i][j] = poseMatrix[i * 4 + j] * SCALE;
                    } else {
                        pose[i][j] = poseMatrix[i * 4 + j];
                    }
                }
            }

            double[][] R = new double[3][3];
            double[] T = new double[3];
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    R[i][j] = pose[i][j];
                }
            }
            for (int i = 0; i < 3; i++) {
                T[i] = pose[i][3];
            }

            RealMatrix rotation = new Array2DRowRealMatrix(R);
            RealMatrix translation = new Array2DRowRealMatrix(T);
            MatrixState.set_model_view_matrix(rotation, translation);
            MyRender.flag = true;

            double[] rawT = new double[3];
            for (int i = 0; i < 3; i++) {
                rawT[i] = poseMatrix[i * 4 + 3];
            }
            slamNavigator.onSlamPose(R, rawT);

            if (!navAligned && navTracker != null && currentPath != null) {
                tryAlignNavigation(currentPath);
            }

            if (!roomSearchActive && !inFloorChange && navTracker != null && navAligned && slamNavigator.isTrackingUsable()) {
                double gx = slamNavigator.getGraphX();
                double gy = slamNavigator.getGraphY();
                double heading = slamNavigator.getGraphHeadingRad();

                NavigationTracker.NavInstruction instr = navTracker.update(gx, gy, heading);
                String displayText = instr.statusMessage != null ? instr.statusMessage : directionToText(instr.direction);
                float arrowRotation = (float) Math.toDegrees(instr.turnAngle);

                lastGoodArrowRotation = arrowRotation;
                lastGoodNavText = displayText;
                lastImuToGraphHeadingOffset = normalizeAngle(heading - smoothedYawRad);
                hasHeadingFallback = true;

                float[] arrowColor = instr.direction.equals("ARRIVED")
                        ? new float[]{1f, 0f, 0f, 1f}
                        : new float[]{0f, 1f, 0f, 1f};

                MyRender.showNavArrow = true;
                MyRender.navArrowAngle = arrowRotation;
                MyRender.navArrowColor = arrowColor;
                runOnUiThread(() -> myTextView.setText(displayText));

                Log.d("NAVINSTR", "graphX=" + gx + " graphY=" + gy
                        + " heading=" + Math.toDegrees(heading)
                        + " turn=" + arrowRotation
                        + " dir=" + instr.direction
                        + " leg=" + navTracker.getCurrentLegIndex()
                        + " scale=" + slamNavigator.getScaleFactor());

                if (navTracker.isAtTarget(gx, gy)) {
                    proximityHitFrames++;
                    if (proximityHitFrames >= PROXIMITY_FRAMES_REQUIRED) {
                        advanceToNextWaypoint();
                        proximityHitFrames = 0;
                    }
                } else {
                    proximityHitFrames = 0;
                }
            } else if (navTracker != null && navAligned && slamNavigator.isPoseStale()) {
                updateNavigationWithoutUsableSlam(slamStateToText(lastSlamTrackingState));
            } else if (navTracker != null && !navAligned) {
                Log.d("NAVINSTR", "Waiting for SLAM alignment -- navTracker exists but navAligned=false");
            }

        } else {
            slamNavigator.onTrackingLost();
            updateNavigationWithoutUsableSlam(slamStateToText(lastSlamTrackingState));
        }

        return rgb;
    }

    protected List<? extends CameraBridgeViewBase> getCameraViewList() {
        return Collections.singletonList(mOpenCvCameraView);
    }

    protected void onCameraPermissionGranted() {
        List<? extends CameraBridgeViewBase> cameraViews = getCameraViewList();
        if (cameraViews == null) return;
        for (CameraBridgeViewBase cameraBridgeViewBase : cameraViews) {
            if (cameraBridgeViewBase != null) {
                cameraBridgeViewBase.setCameraPermissionGranted();
            }
        }
    }

    public boolean getPermissionCamera(Activity activity) {
        int cameraPermissionCheck = ContextCompat.checkSelfPermission(activity, Manifest.permission.CAMERA);
        int readPermissionCheck = ContextCompat.checkSelfPermission(activity, Manifest.permission.READ_EXTERNAL_STORAGE);
        int writePermissionCheck = ContextCompat.checkSelfPermission(activity, Manifest.permission.WRITE_EXTERNAL_STORAGE);
        int activityRecognitionCheck = ContextCompat.checkSelfPermission(activity, Manifest.permission.ACTIVITY_RECOGNITION);
        if (cameraPermissionCheck != PackageManager.PERMISSION_GRANTED
                || readPermissionCheck != PackageManager.PERMISSION_GRANTED
                || writePermissionCheck != PackageManager.PERMISSION_GRANTED
                || activityRecognitionCheck != PackageManager.PERMISSION_GRANTED) {
            String[] permissions = new String[]{Manifest.permission.CAMERA, Manifest.permission.READ_EXTERNAL_STORAGE, Manifest.permission.WRITE_EXTERNAL_STORAGE, Manifest.permission.ACTIVITY_RECOGNITION};
            ActivityCompat.requestPermissions(activity, permissions, 0);
            return false;
        } else {
            onCameraPermissionGranted();
            return true;
        }
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);

        boolean cameraGranted = ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA)
                == PackageManager.PERMISSION_GRANTED;
        boolean activityRecognitionGranted = ContextCompat.checkSelfPermission(this, Manifest.permission.ACTIVITY_RECOGNITION)
                == PackageManager.PERMISSION_GRANTED;

        Log.i(TAG, "onRequestPermissionsResult: cameraGranted=" + cameraGranted + " activityRecognitionGranted=" + activityRecognitionGranted);

        if (cameraGranted && mOpenCvCameraView != null) {
            mOpenCvCameraView.setCameraPermissionGranted();
            mOpenCvCameraView.enableView();
        }

        if (activityRecognitionGranted) {
            if (stepDetectorSensor == null) {
                stepDetectorSensor = sensorManager.getDefaultSensor(Sensor.TYPE_STEP_DETECTOR);
                Log.i(TAG, "onRequestPermissionsResult: re-fetched stepDetectorSensor=" + stepDetectorSensor);
            }
            if (stepDetectorSensor != null) {
                sensorManager.registerListener(this, stepDetectorSensor, SensorManager.SENSOR_DELAY_NORMAL);
            }
        }
    }

    void readFileOnLine(String strFileName) throws Exception {
        int REQUEST_EXTERNAL_STORAGE = 1;
        String[] PERMISSIONS_STORAGE = {
                Manifest.permission.READ_EXTERNAL_STORAGE,
                Manifest.permission.WRITE_EXTERNAL_STORAGE
        };
        int permission = ActivityCompat.checkSelfPermission(VslamActivity.this, Manifest.permission.WRITE_EXTERNAL_STORAGE);

        if (permission != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(VslamActivity.this, PERMISSIONS_STORAGE, REQUEST_EXTERNAL_STORAGE);
        }
        FileInputStream fis = new FileInputStream(new File(strFileName));
        DataInputStream dataIO = new DataInputStream(fis);
        String strLine = null;
        while ((strLine = dataIO.readLine()) != null) {
            Log.i(TAG, strLine + "+++++++++++++++++++++++++++++++++++++++");
        }
        dataIO.close();
        fis.close();
    }

    private BaseLoaderCallback mLoaderCallback = new BaseLoaderCallback(this) {
        @Override
        public void onManagerConnected(int status) {
            switch (status) {
                case LoaderCallbackInterface.SUCCESS: {
                    Log.i(TAG, "OpenCV loaded successfully");
                    mOpenCvCameraView.enableView();
                }
                break;
                default: {
                    super.onManagerConnected(status);
                }
                break;
            }
        }
    };
}