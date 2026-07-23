package com.vslam.orbslam3.vslamactivity.navigation;

import android.util.Log;

/**
 * Converts ORB-SLAM3 camera poses into the 2D graph coordinate system.
 *
 * ORB-SLAM3 monocular pose is not automatically in building meters. We keep a
 * scale estimate from steps, and we align the SLAM coordinate frame to the graph
 * when the start node is confirmed. This class also detects lost/frozen tracking.
 */
public class SlamNavigator {

    private static final double METERS_PER_STEP = 0.70;
    private static final int SCALE_WINDOW_STEPS = 10;
    private static final double MIN_SLAM_DISTANCE_FOR_SCALE = 0.01;

    private static final double STALE_POSE_EPSILON = 1e-9;
    private static final int STALE_POSE_FRAME_THRESHOLD = 8;

    private int stepsSinceWindowStart = 0;
    private double slamDistanceSinceWindowStart = 0;
    private double[] lastSlamTranslation = null;
    private double[] lastRawTranslation = null;
    private int consecutiveIdenticalPoses = 0;

    private double scaleFactor = 1.0;

    private volatile boolean aligned = false;
    private double alignRotationRad = 0;
    private double alignOffsetGraphX = 0;
    private double alignOffsetGraphY = 0;
    private double slamOriginX = 0;
    private double slamOriginY = 0;

    private volatile double currentSlamX = 0;
    private volatile double currentSlamY = 0;
    private volatile double currentSlamHeadingRad = 0;
    private volatile boolean haveSlamPose = false;
    private volatile boolean trackingLost = true;

    public void reset() {
        stepsSinceWindowStart = 0;
        slamDistanceSinceWindowStart = 0;
        lastSlamTranslation = null;
        lastRawTranslation = null;
        consecutiveIdenticalPoses = 0;
        scaleFactor = 1.0;
        aligned = false;
        haveSlamPose = false;
        trackingLost = true;
        currentSlamX = 0;
        currentSlamY = 0;
        currentSlamHeadingRad = 0;
    }

    public void onStep() {
        stepsSinceWindowStart++;
        maybeUpdateScale();
    }

    public void onSlamPose(double[][] R, double[] T) {
        if (R == null || T == null || T.length < 3) {
            onTrackingLost();
            return;
        }

        trackingLost = false;

        if (lastRawTranslation != null
                && Math.abs(T[0] - lastRawTranslation[0]) < STALE_POSE_EPSILON
                && Math.abs(T[1] - lastRawTranslation[1]) < STALE_POSE_EPSILON
                && Math.abs(T[2] - lastRawTranslation[2]) < STALE_POSE_EPSILON) {
            consecutiveIdenticalPoses++;
        } else {
            consecutiveIdenticalPoses = 0;
        }
        lastRawTranslation = new double[]{T[0], T[1], T[2]};

        // For phone walking, use SLAM X/Z as horizontal plane.
        double slamX = T[0];
        double slamZ = T[2];

        if (lastSlamTranslation != null) {
            double dx = slamX - lastSlamTranslation[0];
            double dz = slamZ - lastSlamTranslation[2];
            slamDistanceSinceWindowStart += Math.sqrt(dx * dx + dz * dz);
        }
        lastSlamTranslation = new double[]{slamX, T[1], slamZ};

        // Heading from camera forward axis projected onto X/Z plane.
        double forwardX = R[2][0];
        double forwardZ = R[0][0];
        double headingRad = Math.atan2(forwardX, forwardZ);

        Log.d("HEADING",
                "R02=" + R[0][2]
                        + " R22=" + R[2][2]
                        + " heading=" + Math.toDegrees(headingRad));

        currentSlamX = slamX;
        currentSlamY = slamZ;
        currentSlamHeadingRad = headingRad;
        haveSlamPose = true;
    }

    public void onTrackingLost() {
        trackingLost = true;
    }

    public boolean hasPose() {
        return haveSlamPose;
    }

    public boolean isTrackingLost() {
        return trackingLost;
    }

    public boolean isPoseStale() {
        return consecutiveIdenticalPoses >= STALE_POSE_FRAME_THRESHOLD;
    }

    public boolean isTrackingUsable() {
        return haveSlamPose && !trackingLost && !isPoseStale();
    }

    private void maybeUpdateScale() {
        if (stepsSinceWindowStart < SCALE_WINDOW_STEPS) return;
        if (slamDistanceSinceWindowStart < MIN_SLAM_DISTANCE_FOR_SCALE) return;

        double realDistance = stepsSinceWindowStart * METERS_PER_STEP;
        double newEstimate = realDistance / slamDistanceSinceWindowStart;

        // Clamp to avoid crazy jumps if one window is noisy.
        newEstimate = Math.max(0.10, Math.min(newEstimate, 20.0));
        scaleFactor = (scaleFactor * 0.70) + (newEstimate * 0.30);

        stepsSinceWindowStart = 0;
        slamDistanceSinceWindowStart = 0;
    }

    /**
     * Align current SLAM pose to a known graph node and known graph heading.
     * Call after the start node is confirmed.
     */
    public void align(NavNode graphNode, double referenceHeadingRad) {
        if (!haveSlamPose || graphNode == null) return;

        slamOriginX = currentSlamX;
        slamOriginY = currentSlamY;
        alignRotationRad = normalizeAngle(referenceHeadingRad - currentSlamHeadingRad);
        alignOffsetGraphX = graphNode.x;
        alignOffsetGraphY = graphNode.y;
        aligned = true;
    }

    /**
     * Re-align at the current real/known graph node. Useful after OCR/classifier
     * confirms a waypoint.
     */
    public void realignAtNode(NavNode graphNode, double referenceHeadingRad) {
        align(graphNode, referenceHeadingRad);
    }

    public boolean isAligned() {
        return aligned;
    }

    public double getGraphX() {
        if (!aligned) return 0;
        double dx = (currentSlamX - slamOriginX) * scaleFactor;
        double dy = (currentSlamY - slamOriginY) * scaleFactor;
        double rotatedX = dx * Math.cos(alignRotationRad) - dy * Math.sin(alignRotationRad);
        return alignOffsetGraphX + rotatedX;
    }

    public double getGraphY() {
        if (!aligned) return 0;
        double dx = (currentSlamX - slamOriginX) * scaleFactor;
        double dy = (currentSlamY - slamOriginY) * scaleFactor;
        double rotatedY = dx * Math.sin(alignRotationRad) + dy * Math.cos(alignRotationRad);
        return alignOffsetGraphY + rotatedY;
    }

    public double getGraphHeadingRad() {
        if (!aligned) return 0;
        return normalizeAngle(currentSlamHeadingRad + alignRotationRad);
    }

    public double getScaleFactor() {
        return scaleFactor;
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
