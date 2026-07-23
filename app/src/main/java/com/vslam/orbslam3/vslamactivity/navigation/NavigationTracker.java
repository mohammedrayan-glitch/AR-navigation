package com.vslam.orbslam3.vslamactivity.navigation;

import android.util.Log;

import java.util.List;

/**
 * Tracks progress along the computed graph path.
 *
 * This keeps the good behavior:
 * - The arrow follows SLAM/AR heading in real time.
 * - graphX/graphY are still used for continuous direction and distance.
 *
 * The local turn hint is used only near the physical turn node, so the app
 * will not say "turn right/left" just because the camera saw a future node
 * from far away.
 */
public class NavigationTracker {

    private final List<NavNode> path;
    private volatile int currentLeg = 0;

    // If the app reaches nodes too early, decrease to 1.2–1.4.
    // If it never advances, increase to 1.8–2.2.
    private static final double ARRIVAL_RADIUS = 1.6;

    private static final double LOOKAHEAD_RADIUS = ARRIVAL_RADIUS * 2.2;
    private static final double FORWARD_DEADZONE_DEG = 15.0;
    private static final double TURN_AROUND_DEADZONE_DEG = 145.0;

    // Local turn hint activates only when we are close to the source/turn node.
    private static final double LOCAL_TURN_HINT_SOURCE_RADIUS = 2.0;

    // If all LEFT/RIGHT instructions are physically reversed, change to true.
    private static final boolean MIRROR_LOCAL_TURNS = false;

    private int activeHintLegIndex = -1;
    private double activeHintReferenceHeadingRad = Double.NaN;

    public NavigationTracker(List<NavNode> path) {
        this.path = path;
    }

    public boolean isFinished() {
        return path == null || path.isEmpty() || currentLeg >= path.size() - 1;
    }

    public void advanceWaypoint() {
        if (!isFinished()) {
            currentLeg++;
            resetLocalHint();
        }
    }

    public void advanceTwoWaypoints() {
        advanceWaypoint();
        advanceWaypoint();
    }

    public NavNode getCurrentSource() {
        if (path == null || path.isEmpty()) {
            return null;
        }
        int index = Math.min(currentLeg, path.size() - 1);
        return path.get(index);
    }

    public NavNode getCurrentTarget() {
        if (isFinished()) {
            return null;
        }
        return path.get(currentLeg + 1);
    }

    public NavNode getNodeAfterCurrentTarget() {
        if (path == null || currentLeg + 2 >= path.size()) {
            return null;
        }
        return path.get(currentLeg + 2);
    }

    public boolean isAtTarget(double graphX, double graphY) {
        NavNode target = getCurrentTarget();
        return target != null && distance(graphX, graphY, target.x, target.y) <= ARRIVAL_RADIUS;
    }

    public boolean isNearNodeAfterTarget(double graphX, double graphY) {
        NavNode lookahead = getNodeAfterCurrentTarget();
        return lookahead != null && distance(graphX, graphY, lookahead.x, lookahead.y) <= LOOKAHEAD_RADIUS;
    }

    public boolean isNearCurrentSource(double graphX, double graphY) {
        NavNode source = getCurrentSource();
        return source != null && distance(graphX, graphY, source.x, source.y) <= LOCAL_TURN_HINT_SOURCE_RADIUS;
    }

    public boolean isFinalNode(String nodeId) {
        if (path == null || path.isEmpty() || nodeId == null) return false;
        NavNode last = path.get(path.size() - 1);
        return last != null && nodeId.equals(last.id);
    }

    public void finishNow() {
        if (path == null || path.isEmpty()) return;
        currentLeg = path.size() - 1;
        resetLocalHint();
    }

    public NavInstruction update(double graphX, double graphY, double headingRad) {
        if (isFinished()) {
            return new NavInstruction("ARRIVED", 0, 0, "Arrived!");
        }

        NavNode source = getCurrentSource();
        NavNode target = getCurrentTarget();

        if (target == null) {
            return new NavInstruction("ARRIVED", 0, 0, "Arrived!");
        }

        String targetName = target.label != null ? target.label : target.id;

        // Original good behavior: live SLAM graph position -> target node.
        double targetBearing = bearing(graphX, graphY, target.x, target.y);
        double turnAngle = normalizeAngle(targetBearing - headingRad);

        Log.d("NAVDEBUG",
                "pos=(" + graphX + "," + graphY + ") "
                        + "target=" + target.id
                        + " targetBearing=" + Math.toDegrees(targetBearing)
                        + " heading=" + Math.toDegrees(headingRad)
                        + " turn=" + Math.toDegrees(turnAngle));

        double absDeg = Math.abs(Math.toDegrees(turnAngle));

        /*
         * Local turn hint:
         * Used only for local N/E/S/W transitions inside the same base node
         * and only when SLAM says we are close to the turn node.
         */
        Double localTurnHintRad = localTurnHintRad(source, target);
        if (localTurnHintRad != null && isNearCurrentSource(graphX, graphY)) {
            if (activeHintLegIndex != currentLeg || Double.isNaN(activeHintReferenceHeadingRad)) {
                activeHintLegIndex = currentLeg;
                activeHintReferenceHeadingRad = headingRad;
            }

            double hint = MIRROR_LOCAL_TURNS ? -localTurnHintRad : localTurnHintRad;
            double hintedBearing = normalizeAngle(activeHintReferenceHeadingRad + hint);

            turnAngle = normalizeAngle(hintedBearing - headingRad);
            absDeg = Math.abs(Math.toDegrees(turnAngle));
        } else if (activeHintLegIndex != currentLeg) {
            resetLocalHint();
        }

        double dist = distance(graphX, graphY, target.x, target.y);

        String direction;
        String statusMessage;

        if (absDeg < FORWARD_DEADZONE_DEG) {
            direction = "FORWARD";
            statusMessage = "Go straight toward " + targetName;
        } else if (absDeg >= TURN_AROUND_DEADZONE_DEG) {
            if (turnAngle > 0) {
                direction = "RIGHT";
                statusMessage = "Turn around right toward " + targetName;
            } else {
                direction = "LEFT";
                statusMessage = "Turn around left toward " + targetName;
            }
        } else {
            if (turnAngle > 0) {
                direction = "RIGHT";
                statusMessage = "Turn right toward " + targetName;
            } else {
                direction = "LEFT";
                statusMessage = "Turn left toward " + targetName;
            }
        }

        return new NavInstruction(direction, turnAngle, dist, statusMessage);
    }

    private void resetLocalHint() {
        activeHintLegIndex = -1;
        activeHintReferenceHeadingRad = Double.NaN;
    }

    /**
     * Returns a relative local turn hint for transitions inside the same base node.
     *
     * Example:
     * A3E -> A3N should be RIGHT according to your physical layout.
     *
     * This method is NOT used for cross-section movement such as A3E -> B3W.
     */
    private Double localTurnHintRad(NavNode source, NavNode target) {
        if (source == null || target == null || source.id == null || target.id == null) {
            return null;
        }

        String from = source.id.trim().toUpperCase();
        String to = target.id.trim().toUpperCase();

        if (from.length() < 3 || to.length() < 3) return null;

        char fromDir = from.charAt(from.length() - 1);
        char toDir = to.charAt(to.length() - 1);

        if (!isCompassDir(fromDir) || !isCompassDir(toDir)) return null;

        String fromBase = from.substring(0, from.length() - 1);
        String toBase = to.substring(0, to.length() - 1);

        // Only local turns inside the same section/floor node, e.g. A3E -> A3N.
        if (!fromBase.equals(toBase)) return null;

        int fromIndex = localDirIndex(fromDir);
        int toIndex = localDirIndex(toDir);

        int diff = (toIndex - fromIndex + 4) % 4;

        if (diff == 0) return 0.0;
        if (diff == 1) return Math.toRadians(-90); // RIGHT
        if (diff == 3) return Math.toRadians(90);  // LEFT
        return Math.PI;                            // U-turn
    }

    private boolean isCompassDir(char c) {
        return c == 'N' || c == 'E' || c == 'S' || c == 'W';
    }

    /**
     * Order chosen so E -> N becomes RIGHT, matching A3E -> A3N.
     */
    private int localDirIndex(char dir) {
        switch (dir) {
            case 'N': return 0;
            case 'W': return 1;
            case 'S': return 2;
            case 'E': return 3;
            default: return -1;
        }
    }

    private double bearing(double x1, double y1, double x2, double y2) {
        return Math.atan2(y2 - y1, x2 - x1);
    }

    private double distance(double x1, double y1, double x2, double y2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        return Math.sqrt(dx * dx + dy * dy);
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    public int getCurrentLegIndex() {
        return currentLeg;
    }

    public static class NavInstruction {
        public final String direction;
        public final double turnAngle;
        public final double distanceToTarget;
        public final String statusMessage;

        public NavInstruction(String direction, double turnAngle, double distanceToTarget, String statusMessage) {
            this.direction = direction;
            this.turnAngle = turnAngle;
            this.distanceToTarget = distanceToTarget;
            this.statusMessage = statusMessage;
        }
    }
}
