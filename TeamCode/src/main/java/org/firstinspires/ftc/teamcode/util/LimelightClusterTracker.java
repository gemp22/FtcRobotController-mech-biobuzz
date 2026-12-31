package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * LimelightClusterTracker detects and tracks rows of 4 AprilTag clusters using a Limelight 3A camera.
 */
public class LimelightClusterTracker {

    public enum Mode {
        OFF,
        DETECTING,
        TRACKING
    }

    public enum UpwardCluster {
        FRONT,
        BACK,
        UNKNOWN
    }

    public static final int[] RED_BACK_TAG_IDS = {30, 31, 32, 33};
    public static final int[] RED_FRONT_TAG_IDS = {34, 35, 36, 37};
    public static final int[] BLUE_FRONT_TAG_IDS = {38, 39, 40, 41};
    public static final int[] BLUE_BACK_TAG_IDS = {42, 43, 44, 45};

    private static final int MIN_TAGS_FOR_CLUSTER = 1; // Configurable via const
    private static final int CONFIDENCE_WINDOW_SIZE = 10; // Configurable via const
    private static final int LOST_THRESHOLD = 10; // Consecutive lost reads before UNKNOWN
    private static final double CENTER_TOLERANCE_DEG = 5.0; // Tolerance for directly in front vs to the left
//    private static final long RESULT_POLL_INTERVAL_MS = 3000L; // Read cachedResult every 1 second (configurable via constant)
    private static final long RESULT_POLL_INTERVAL_MS = 0L; // Read cachedResult every 1 second (configurable via constant)
    private final ElapsedTime pollTimer = new ElapsedTime();

    private final Limelight3A limelight;
    private Mode mode = Mode.OFF;
    private Alliance.Color trackedAlliance = Alliance.Color.UNKNOWN;
    private LLResult cachedResult = null;
    private boolean isDebugEnabled = false;
    private boolean isPaused = false;
    private LLResult resultBeforePause = null; // Old result to ignore after resuming

    // Sliding windows for detection
    private final List<Alliance.Color> allianceWindow = new ArrayList<>();
    private final List<Alliance.Quadrant> quadrantWindow = new ArrayList<>();

    // Sliding window for tracking
    private final List<UpwardCluster> upwardWindow = new ArrayList<>();
    private int consecutiveLostReads = 0;

    public static class DetectionResult {
        private final Alliance.Color alliance;
        private final Alliance.Quadrant quadrant;

        public DetectionResult(Alliance.Color alliance, Alliance.Quadrant quadrant) {
            this.alliance = alliance;
            this.quadrant = quadrant;
        }

        public Alliance.Color getAlliance() {
            return alliance;
        }

        public Alliance.Quadrant getQuadrant() {
            return quadrant;
        }

        public boolean isConfident() {
            return alliance != Alliance.Color.UNKNOWN && quadrant != Alliance.Quadrant.UNKNOWN;
        }
    }

    public static class ClusterPositionResult {
        private final boolean valid;
        private final double tx;
        private final double distanceInches;

        public ClusterPositionResult(boolean valid, double tx, double distanceInches) {
            this.valid = valid;
            this.tx = tx;
            this.distanceInches = distanceInches;
        }

        public boolean isValid() {
            return valid;
        }

        // Horizontal angle to cluster center (degrees).
        public double getTx() {
            return tx;
        }

        // Straight-line distance to cluster center (inches).
        public double getDistanceInches() {
            return distanceInches;
        }
    }

    private static class ClusterCenterEstimate {
        final double x;
        final double z;

        ClusterCenterEstimate(double x, double z) {
            this.x = x;
            this.z = z;
        }
    }

    public LimelightClusterTracker(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public void setMode(Mode mode) {
        this.mode = mode;
        pollTimer.reset();
    }

    /**
     * Enables or disables printing every result to the log. Keep it off in matches: it prints on every loop.
     */
    public void setDebug(boolean enable) {
        this.isDebugEnabled = enable;
    }

    /**
     * Pauses or resumes reading results from the Limelight. While paused there is no valid cluster.
     * Safe to call on every loop.
     */
    public void setPaused(boolean pause) {
        if (limelight == null || pause == isPaused) return;
        isPaused = pause;
        if (pause) {
            limelight.pause();
        } else {
            // The Limelight still holds its last result from before the pause: don't aim with it
            resultBeforePause = limelight.getLatestResult();
            limelight.start();
        }
    }

    public boolean isPaused() {
        return isPaused;
    }

    public Mode getMode() {
        return mode;
    }

    public Alliance.Color getTrackedAlliance() {
        return trackedAlliance;
    }

    /**
     * Starts alliance and quadrant detection. Switches Limelight pipeline to 0.
     */
    public void startDetecting() {
        this.mode = Mode.DETECTING;
        pollTimer.reset();
        if (limelight != null) {
            limelight.pipelineSwitch(0);
        }
        allianceWindow.clear();
        quadrantWindow.clear();
    }

    /**
     * Sets alliance color to track. Switches pipeline to 1 for BLUE and 2 for RED.
     */
    public void setAllianceToTrack(Alliance.Color alliance) {
        this.trackedAlliance = alliance;
        this.mode = Mode.TRACKING;
        pollTimer.reset();
        if (limelight != null) {
            if (alliance == Alliance.Color.BLUE) {
                limelight.pipelineSwitch(1);
            } else if (alliance == Alliance.Color.RED) {
                limelight.pipelineSwitch(2);
            }
        }
        upwardWindow.clear();
        consecutiveLostReads = 0;
    }

    /**
     * Called once per loop to poll the Limelight results every 1 second (configurable via RESULT_POLL_INTERVAL_MS).
     */
    public void update() {
        if (limelight == null || mode == Mode.OFF || isPaused) {
            cachedResult = null;
            return;
        }

        if (pollTimer.milliseconds() >= RESULT_POLL_INTERVAL_MS) {
            pollTimer.reset();
            cachedResult = limelight.getLatestResult();
            if (cachedResult == resultBeforePause) {
                cachedResult = null; // No new result since resuming
            } else {
                resultBeforePause = null;
            }
            if (isDebugEnabled) {
                System.out.printf(Locale.US, "[%.3fs] LIMELIGHT_TRACKER update (polled): mode=%s, resultValid=%s, fiducials=%d%n",
                        System.currentTimeMillis() / 1000.0,
                        mode,
                        (cachedResult != null && cachedResult.isValid()),
                        (cachedResult != null ? cachedResult.getFiducialResults().size() : 0));
            }
        }

        if (mode == Mode.DETECTING) {
            evaluateDetection();
        } else if (mode == Mode.TRACKING) {
            evaluateTracking();
        }
    }

    private boolean isTagUpright(FiducialResult tag) {
        Pose3D pose = tag.getRobotPoseTargetSpace();
        if (pose == null) return true;
        YawPitchRollAngles orientation = pose.getOrientation();
        double roll = orientation.getRoll(AngleUnit.DEGREES);
        return Math.abs(roll) < 90.0;
    }

    private boolean isClusterPresentAndUpright(List<FiducialResult> fiducials, int[] tagIds, boolean requireUpright) {
        int detectedCount = 0;
        boolean allUpright = true;
        boolean allUpsideDown = true;

        for (FiducialResult fid : fiducials) {
            boolean matches = false;
            for (int id : tagIds) {
                if (fid.getFiducialId() == id) {
                    matches = true;
                    break;
                }
            }
            if (matches) {
                detectedCount++;
                boolean upright = isTagUpright(fid);
                if (!upright) allUpright = false;
                if (upright) allUpsideDown = false;
            }
        }

        if (detectedCount < MIN_TAGS_FOR_CLUSTER) {
            return false;
        }
        return requireUpright ? allUpright : allUpsideDown;
    }

    private ClusterCenterEstimate getClusterCenterSimplified(List<FiducialResult> fiducials, int[] tagIds) {
        if (isDebugEnabled) {
            System.out.printf(Locale.US, "[%.3fs] LIMELIGHT_TRACKER getClusterCenterSimplified: looking for tagIds=%s in total fiducials=%d%n",
                    System.currentTimeMillis() / 1000.0, java.util.Arrays.toString(tagIds), fiducials.size());
        }

        // Physical horizontal offsets from the cluster center (meters).
        // Index 0: -6.5 in (-0.1651 m)
        // Index 1: -2.75 in (-0.06985 m)
        // Index 2: +2.75 in (+0.06985 m)
        // Index 3: +6.5 in (+0.1651 m)
        double[] offsetsMeters = {
                -0.1651,
                -0.06985,
                0.06985,
                0.1651
        };

        double sumX = 0.0;
        double sumZ = 0.0;
        int validCount = 0;

        for (FiducialResult tag : fiducials) {
            int tagIndex = -1;
            for (int i = 0; i < tagIds.length; i++) {
                if (tag.getFiducialId() == tagIds[i]) {
                    tagIndex = i;
                    break;
                }
            }

            if (tagIndex == -1 || tagIndex >= offsetsMeters.length) {
                continue;
            }

            double tx = tag.getTargetXDegrees();
            
            // Get forward distance Z from target pose camera space, or default to 2.0 meters if unavailable
            double zTag = 2.0;
            Pose3D targetPose = tag.getTargetPoseCameraSpace();
            if (targetPose != null && targetPose.getPosition() != null && targetPose.getPosition().z > 0.01) {
                zTag = targetPose.getPosition().z;
            }

            if (isDebugEnabled) {
                System.out.printf(Locale.US, "[%.3fs]   -> simplified matched tagID=%d at index=%d, tx=%.2f, z=%.2f%n",
                        System.currentTimeMillis() / 1000.0, tag.getFiducialId(), tagIndex, tx, zTag);
            }

            // Compute lateral X position in camera space from tx and z: x = z * tan(tx)
            double xTag = zTag * Math.tan(Math.toRadians(tx));

            // Compensate for the AprilTag offset distance from the cluster center
            double offset = offsetsMeters[tagIndex];
            double xCluster = xTag - offset;
            double zCluster = zTag;

            if (!Double.isFinite(xCluster) || !Double.isFinite(zCluster) || zCluster <= 0.01) {
                continue;
            }

            sumX += xCluster;
            sumZ += zCluster;
            validCount++;
        }

        if (validCount == 0) {
            return null;
        }

        return new ClusterCenterEstimate(
                sumX / validCount,
                sumZ / validCount
        );
    }

    // --- Original 3D-pose-based getClusterCenter (commented out for easy toggle) ---
    /*
    private ClusterCenterEstimate getClusterCenter(List<FiducialResult> fiducials, int[] tagIds) {
        System.out.printf(Locale.US, "[%.3fs] LIMELIGHT_TRACKER getClusterCenter: looking for tagIds=%s in total fiducials=%d%n",
                System.currentTimeMillis() / 1000.0, java.util.Arrays.toString(tagIds), fiducials.size());
        double[] offsetsMeters = {
                -0.1651,
                -0.06985,
                0.06985,
                0.1651
        };

        double sumX = 0.0;
        double sumZ = 0.0;
        int validCount = 0;

        for (FiducialResult tag : fiducials) {
            int tagIndex = -1;

            for (int i = 0; i < tagIds.length; i++) {
                if (tag.getFiducialId() == tagIds[i]) {
                    tagIndex = i;
                    break;
                }
            }

            if (tagIndex == -1 || tagIndex >= offsetsMeters.length) {
                continue;
            }

            Pose3D targetPose = tag.getTargetPoseCameraSpace();
            System.out.printf(Locale.US, "[%.3fs]   -> matched tagID=%d at index=%d, targetPose=%s%n",
                    System.currentTimeMillis() / 1000.0, tag.getFiducialId(), tagIndex, targetPose);

            if (targetPose == null ||
                    targetPose.getPosition() == null ||
                    targetPose.getOrientation() == null) {
                continue;
            }

            double xTag = targetPose.getPosition().x;
            double zTag = targetPose.getPosition().z;
            double yaw = targetPose.getOrientation()
                    .getYaw(AngleUnit.RADIANS);

            double offset = offsetsMeters[tagIndex];
            double offsetXCamera = offset * Math.cos(yaw);
            double offsetZCamera = -offset * Math.sin(yaw);

            double xCluster = xTag - offsetXCamera;
            double zCluster = zTag - offsetZCamera;

            if (!Double.isFinite(xCluster) ||
                    !Double.isFinite(zCluster) ||
                    zCluster <= 0.01) {
                continue;
            }

            sumX += xCluster;
            sumZ += zCluster;
            validCount++;
        }

        if (validCount == 0) {
            return null;
        }

        return new ClusterCenterEstimate(
                sumX / validCount,
                sumZ / validCount
        );
    }
    */

    public static class ClusterTxEstimate {
        private final double tx;
        public ClusterTxEstimate(double tx) {
            this.tx = tx;
        }
        public double getTx() {
            return tx;
        }
    }

    private ClusterTxEstimate getClusterCenterTxOnly(List<FiducialResult> fiducials, int[] tagIds) {
        if (isDebugEnabled) {
            System.out.printf(Locale.US, "[%.3fs] LIMELIGHT_TRACKER getClusterCenterTxOnly: looking for tagIds=%s in total fiducials=%d%n",
                    System.currentTimeMillis() / 1000.0, java.util.Arrays.toString(tagIds), fiducials.size());
        }

        // Angular offsets from cluster center in degrees, assuming 4 tags separated by 3 degrees each.
        // Index 0: -4.5 deg
        // Index 1: -1.5 deg
        // Index 2: +1.5 deg
        // Index 3: +4.5 deg
        double[] offsetsDeg = {
                -4.5,
                -1.5,
                1.5,
                4.5
        };

        double sumTx = 0.0;
        int validCount = 0;

        for (FiducialResult tag : fiducials) {
            int tagIndex = -1;
            for (int i = 0; i < tagIds.length; i++) {
                if (tag.getFiducialId() == tagIds[i]) {
                    tagIndex = i;
                    break;
                }
            }

            if (tagIndex == -1 || tagIndex >= offsetsDeg.length) {
                continue;
            }

            // Use ONLY getTargetXDegrees() (tx), do not use getPosition().z at all
            double tx = tag.getTargetXDegrees();
            double offset = offsetsDeg[tagIndex];
            double clusterTx = tx - offset;

            if (!Double.isFinite(clusterTx)) {
                continue;
            }

            if (isDebugEnabled) {
                System.out.printf(Locale.US, "[%.3fs]   -> tx-only matched tagID=%d at index=%d, tx=%.2f, clusterTx=%.2f%n",
                        System.currentTimeMillis() / 1000.0, tag.getFiducialId(), tagIndex, tx, clusterTx);
            }

            sumTx += clusterTx;
            validCount++;
        }

        if (validCount == 0) {
            return null;
        }

        return new ClusterTxEstimate(sumTx / validCount);
    }

    public ClusterPositionResult getClusterPositionTxOnly() {
        if (cachedResult == null || !cachedResult.isValid() || mode != Mode.TRACKING) {
            return new ClusterPositionResult(false, 0.0, 0.0);
        }

        List<FiducialResult> fiducials = cachedResult.getFiducialResults();

        int[] tagIds = (trackedAlliance == Alliance.Color.RED) ? RED_FRONT_TAG_IDS : BLUE_BACK_TAG_IDS;
        boolean presentUpright = isClusterPresentAndUpright(fiducials, tagIds, true);

        if (!presentUpright) {
            tagIds = (trackedAlliance == Alliance.Color.RED) ? RED_BACK_TAG_IDS : BLUE_FRONT_TAG_IDS;
            presentUpright = isClusterPresentAndUpright(fiducials, tagIds, true);
        }

        if (!presentUpright) {
            return new ClusterPositionResult(false, 0.0, 0.0);
        }

        ClusterTxEstimate est = getClusterCenterTxOnly(fiducials, tagIds);
        if (est == null) {
            return new ClusterPositionResult(false, 0.0, 0.0);
        }

        return new ClusterPositionResult(true, est.getTx(), 0.0);
    }

    private void evaluateDetection() {
        if (cachedResult == null || !cachedResult.isValid()) {
            return;
        }

        List<FiducialResult> fiducials = cachedResult.getFiducialResults();

        Alliance.Color detectedAlliance = Alliance.Color.UNKNOWN;
        Alliance.Quadrant detectedQuadrant = Alliance.Quadrant.UNKNOWN;

        boolean redFrontUpright = isClusterPresentAndUpright(fiducials, RED_FRONT_TAG_IDS, true);

        boolean blueBackUpright = isClusterPresentAndUpright(fiducials, BLUE_BACK_TAG_IDS, true);

        if (redFrontUpright) {
            ClusterCenterEstimate center = getClusterCenterSimplified(fiducials, RED_FRONT_TAG_IDS);

            if (center != null) {
                double redFrontTx = Math.toDegrees(Math.atan2(center.x, center.z));

                if (Math.abs(redFrontTx) <= CENTER_TOLERANCE_DEG) {
                    detectedQuadrant = Alliance.Quadrant.FRONT_RED;
                    detectedAlliance = Alliance.Color.RED;
                } else if (redFrontTx < -CENTER_TOLERANCE_DEG) {
                    detectedQuadrant = Alliance.Quadrant.FRONT_BLUE;
                    detectedAlliance = Alliance.Color.BLUE;
                }
            }

        } else if (blueBackUpright) {
            ClusterCenterEstimate center = getClusterCenterSimplified(fiducials, BLUE_BACK_TAG_IDS);

            if (center != null) {
                double blueBackTx = Math.toDegrees(Math.atan2(center.x, center.z));

                if (Math.abs(blueBackTx) <= CENTER_TOLERANCE_DEG) {
                    detectedQuadrant = Alliance.Quadrant.BACK_BLUE;
                    detectedAlliance = Alliance.Color.BLUE;

                } else if (blueBackTx < -CENTER_TOLERANCE_DEG) {
                    detectedQuadrant = Alliance.Quadrant.BACK_RED;
                    detectedAlliance = Alliance.Color.RED;
                }
            }
        }

        allianceWindow.add(detectedAlliance);
        quadrantWindow.add(detectedQuadrant);

        if (allianceWindow.size() > CONFIDENCE_WINDOW_SIZE) {
            allianceWindow.remove(0);
            quadrantWindow.remove(0);
        }
    }

    private void evaluateTracking() {
        if (cachedResult == null || !cachedResult.isValid()) {
            consecutiveLostReads++;
            return;
        }
        consecutiveLostReads = 0;
        // Tracking evaluation handled in getters
    }

    /**
     * 1) Returns the detected alliance color and quadrant position with sliding window confidence.
     */
    public DetectionResult getDetectionResult() {
        if (allianceWindow.size() < CONFIDENCE_WINDOW_SIZE) {
            return new DetectionResult(Alliance.Color.UNKNOWN, Alliance.Quadrant.UNKNOWN);
        }

        Alliance.Color mostCommonAlliance = getMostFrequent(allianceWindow);
        Alliance.Quadrant mostCommonQuadrant = getMostFrequentQuadrant(quadrantWindow);

        return new DetectionResult(mostCommonAlliance, mostCommonQuadrant);
    }

    /**
     * 2.a) Tracks position of the cluster (tx in degrees angle).
     */
    public ClusterPositionResult getClusterPosition() {
        if (isDebugEnabled) {
            System.out.printf(Locale.US, "[%.3fs] LIMELIGHT_TRACKER getClusterPosition: mode=%s, trackedAlliance=%s, cachedValid=%s%n",
                    System.currentTimeMillis() / 1000.0, mode, trackedAlliance, (cachedResult != null && cachedResult.isValid()));
        }
        if (cachedResult == null || !cachedResult.isValid() || mode != Mode.TRACKING) {
            return new ClusterPositionResult(false, 0.0, 0.0);
        }

        List<FiducialResult> fiducials =
                cachedResult.getFiducialResults();

        int[] tagIds = (trackedAlliance == Alliance.Color.RED) ? RED_FRONT_TAG_IDS : BLUE_BACK_TAG_IDS;

        boolean presentUpright = isClusterPresentAndUpright(fiducials, tagIds, true);

        if (!presentUpright) {
            tagIds = (trackedAlliance == Alliance.Color.RED) ? RED_BACK_TAG_IDS : BLUE_FRONT_TAG_IDS;
            presentUpright = isClusterPresentAndUpright(fiducials, tagIds, true);
        }

        if (!presentUpright) {
            return new ClusterPositionResult(false, 0.0, 0.0);
        }

        // Reconstruct the cluster center.
        ClusterCenterEstimate center = getClusterCenterSimplified(fiducials, tagIds);

        if (center == null) {
            return new ClusterPositionResult(false, 0.0, 0.0);
        }

        // Calculate horizontal angle in degrees.
        double tx = Math.toDegrees(
                Math.atan2(center.x, center.z)
        );

        // Calculate straight-line distance in meters.
        double distanceMeters = Math.sqrt(center.x * center.x + center.z * center.z);

        // Convert meters to inches.
        double distanceInches = distanceMeters * 39.3701;

        return new ClusterPositionResult(true, tx, distanceInches);
    }


    /**
     * 2.b) Tracks which cluster is upward for the selected alliance.
     */
    public UpwardCluster getUpwardCluster() {
        if (consecutiveLostReads >= LOST_THRESHOLD || cachedResult == null || !cachedResult.isValid()) {
            return UpwardCluster.UNKNOWN;
        }

        List<FiducialResult> fiducials = cachedResult.getFiducialResults();
        UpwardCluster currentUpward = UpwardCluster.UNKNOWN;

        if (trackedAlliance == Alliance.Color.RED) {
            boolean frontUpright = isClusterPresentAndUpright(fiducials, RED_FRONT_TAG_IDS, true);
            boolean backUpsideDown = isClusterPresentAndUpright(fiducials, RED_BACK_TAG_IDS, false);
            boolean backPresent = isClusterPresentAndUpright(fiducials, RED_BACK_TAG_IDS, true) || backUpsideDown;

            boolean backUpright = isClusterPresentAndUpright(fiducials, RED_BACK_TAG_IDS, true);
            boolean frontUpsideDown = isClusterPresentAndUpright(fiducials, RED_FRONT_TAG_IDS, false);
            boolean frontPresent = frontUpright || frontUpsideDown;

            if ((frontUpright && (!backPresent || backUpsideDown)) || (backUpsideDown && !frontPresent)) {
                currentUpward = UpwardCluster.FRONT;
            } else if ((backUpright && (!frontPresent || frontUpsideDown)) || (frontUpsideDown && !backPresent)) {
                currentUpward = UpwardCluster.BACK;
            }
        } else if (trackedAlliance == Alliance.Color.BLUE) {
            boolean frontUpright = isClusterPresentAndUpright(fiducials, BLUE_FRONT_TAG_IDS, true);
            boolean backUpsideDown = isClusterPresentAndUpright(fiducials, BLUE_BACK_TAG_IDS, false);
            boolean backPresent = isClusterPresentAndUpright(fiducials, BLUE_BACK_TAG_IDS, true) || backUpsideDown;

            boolean backUpright = isClusterPresentAndUpright(fiducials, BLUE_BACK_TAG_IDS, true);
            boolean frontUpsideDown = isClusterPresentAndUpright(fiducials, BLUE_FRONT_TAG_IDS, false);
            boolean frontPresent = frontUpright || frontUpsideDown;

            if ((frontUpright && (!backPresent || backUpsideDown)) || (backUpsideDown && !frontPresent)) {
                currentUpward = UpwardCluster.FRONT;
            } else if ((backUpright && (!frontPresent || frontUpsideDown)) || (frontUpsideDown && !backPresent)) {
                currentUpward = UpwardCluster.BACK;
            }
        }

        upwardWindow.add(currentUpward);
        if (upwardWindow.size() > CONFIDENCE_WINDOW_SIZE) {
            upwardWindow.remove(0);
        }

        return getMostFrequentUpward(upwardWindow);
    }

    private Alliance.Color getMostFrequent(List<Alliance.Color> list) {
        int redCount = 0;
        int blueCount = 0;
        for (Alliance.Color c : list) {
            if (c == Alliance.Color.RED) redCount++;
            else if (c == Alliance.Color.BLUE) blueCount++;
        }
        if (redCount > blueCount && redCount >= CONFIDENCE_WINDOW_SIZE / 2) return Alliance.Color.RED;
        if (blueCount > redCount && blueCount >= CONFIDENCE_WINDOW_SIZE / 2) return Alliance.Color.BLUE;
        return Alliance.Color.UNKNOWN;
    }

    private Alliance.Quadrant getMostFrequentQuadrant(List<Alliance.Quadrant> list) {
        // Simple majority vote
        Alliance.Quadrant best = Alliance.Quadrant.UNKNOWN;
        int maxCount = 0;
        for (Alliance.Quadrant q : list) {
            if (q == Alliance.Quadrant.UNKNOWN) continue;
            int count = 0;
            for (Alliance.Quadrant item : list) {
                if (item == q) count++;
            }
            if (count > maxCount) {
                maxCount = count;
                best = q;
            }
        }
        return maxCount >= CONFIDENCE_WINDOW_SIZE / 2 ? best : Alliance.Quadrant.UNKNOWN;
    }

    private UpwardCluster getMostFrequentUpward(List<UpwardCluster> list) {
        UpwardCluster best = UpwardCluster.UNKNOWN;
        int maxCount = 0;
        for (UpwardCluster u : list) {
            if (u == UpwardCluster.UNKNOWN) continue;
            int count = 0;
            for (UpwardCluster item : list) {
                if (item == u) count++;
            }
            if (count > maxCount) {
                maxCount = count;
                best = u;
            }
        }
        return maxCount >= CONFIDENCE_WINDOW_SIZE / 2 ? best : UpwardCluster.UNKNOWN;
    }
}
