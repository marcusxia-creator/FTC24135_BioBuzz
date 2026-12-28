package org.firstinspires.ftc.teamcode.src.Subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * Ultra-Optimized Subsystem for automatically identifying and calculating robot heading (tx)
 * and distance relative to the geometric center of 4 preset AprilTag clusters using Pure 2D Geometry.
 *
 * Preserves all values, parameters, methods, and features from LimelightAutoCenter while incorporating:
 * 1. O(1) Array Lookup Table for Tag IDs (replaces nested loops).
 * 2. Zero-Allocation Buffer Pooling (eliminates Garbage Collection pauses per frame).
 * 3. Single-Pass Cluster Accumulation (combines tag processing & decision scoring).
 * 4. Removed unused corner hypotenuse calculations.
 */
public class LimelightSubsystem extends SubsystemBase {

    private final RobotHardware robot;

    private double rawTx = 0.0;
    private double txToCenter = 0.0;
    private double distanceToCenterInches = 0.0;
    private boolean isCenterValid = false;
    private TagCluster activeCluster = null;

    // Physical width of a single AprilTag (in inches)
    private double physicalTagWidthInches = 3.25;

    // Limelight 3A horizontal Field of View in degrees & resolution (960x720 pipeline)
    private static final double LIMELIGHT_3A_HORIZONTAL_FOV_DEGREES = 54.5;
    private static final double CAMERA_FRAME_WIDTH_PIXELS = 960.0;

    // Camera mounting & field target geometry (for single-tag ty vertical trig)
    private double cameraHeightInches = 12.0;  // Height of camera lens center from floor
    private double targetHeightInches = 50;  // Height of AprilTag target center from floor
    private double cameraPitchDegrees = 0.0;   // Tilt angle (+ Up, - Down)

    private double cameraOffsetX = 3.25;
    private double cameraOffsetY = 1.27;

    private double clusterOffsetY = 7.7942286;

    // Detected tag tracking
    private final List<Integer> tagDetected = new ArrayList<>();
    private int maxTagCount = 4;

    // =========================================================================
    // APRILTAG CLUSTERS (Same Tag IDs & X Offsets as LimelightAutoCenter)
    // =========================================================================
    public enum TagCluster {
        CLUSTER_1(Map.of(
                38, -6.5,
                39, -2.75,
                40, 2.75,
                41, 6.5
        )),
        CLUSTER_2(Map.of(
                34, -6.5,
                35, -2.75,
                36, 2.75,
                37, 6.5
        )),
        CLUSTER_3(Map.of(
                45, -6.5,
                44, -2.75,
                43, 2.75,
                42, 6.5
        )),
        CLUSTER_4(Map.of(
                33, -6.5,
                32, -2.75,
                31, 2.75,
                30, 6.5
        ));

        public final Map<Integer, Double> tagXOffsets;

        TagCluster(Map<Integer, Double> tagXOffsets) {
            this.tagXOffsets = tagXOffsets;
        }
    }

    // =========================================================================
    // HIGH-PERFORMANCE OPTIMIZATION STRUCTURES (O(1) Lookup & Buffer Reuse)
    // =========================================================================
    private static class TagMapping {
        final TagCluster cluster;
        final double xOffset;

        TagMapping(TagCluster cluster, double xOffset) {
            this.cluster = cluster;
            this.xOffset = xOffset;
        }
    }

    // Direct O(1) Tag ID Lookup Array (supports Tag IDs 0 to 59)
    private static final TagMapping[] TAG_LOOKUP = new TagMapping[60];

    static {
        for (TagCluster cluster : TagCluster.values()) {
            for (Map.Entry<Integer, Double> entry : cluster.tagXOffsets.entrySet()) {
                int tagId = entry.getKey();
                if (tagId >= 0 && tagId < TAG_LOOKUP.length) {
                    TAG_LOOKUP[tagId] = new TagMapping(cluster, entry.getValue());
                }
            }
        }
    }

    // Fast reusable tag info container
    private static class ValidTagInfo {
        int id;
        double xOffset;
        double tx;
        double ty;
        double area;

        void set(int id, double xOffset, double tx, double ty, double area) {
            this.id = id;
            this.xOffset = xOffset;
            this.tx = tx;
            this.ty = ty;
            this.area = area;
        }
    }

    // Reusable per-cluster accumulator (Zero Heap Allocations during run())
    private static class ClusterTracker {
        final TagCluster cluster;
        int count = 0;
        double sumTy = 0.0;
        double sumArea = 0.0;
        final ValidTagInfo[] tagBuffer = new ValidTagInfo[4];

        ClusterTracker(TagCluster cluster) {
            this.cluster = cluster;
            for (int i = 0; i < tagBuffer.length; i++) {
                tagBuffer[i] = new ValidTagInfo();
            }
        }

        void reset() {
            count = 0;
            sumTy = 0.0;
            sumArea = 0.0;
        }

        void addTag(int id, double xOffset, double tx, double ty, double area) {
            if (count < tagBuffer.length) {
                tagBuffer[count].set(id, xOffset, tx, ty, area);
            }
            count++;
            sumTy += ty;
            sumArea += area;
        }
    }

    // Pre-allocated array of trackers for the 4 clusters
    private final ClusterTracker[] clusterTrackers = new ClusterTracker[TagCluster.values().length];

    public LimelightSubsystem(RobotHardware robot) {
        this.robot = robot;
        TagCluster[] clusters = TagCluster.values();
        for (int i = 0; i < clusters.length; i++) {
            clusterTrackers[i] = new ClusterTracker(clusters[i]);
        }
    }

    /**
     * Configure camera mounting geometry for single-tag ty vertical trigonometry.
     */
    public void setCameraMountingParameters(double cameraHeightInches, double cameraPitchDegrees) {
        this.cameraHeightInches = cameraHeightInches;
        this.cameraPitchDegrees = cameraPitchDegrees;
    }

    public void setTargetHeightInches(double targetHeightInches) {
        this.targetHeightInches = targetHeightInches;
    }

    public void setClusterOffsetY(double clusterOffsetY) {
        this.clusterOffsetY = clusterOffsetY;
    }

    public void setPhysicalTagWidthInches(double widthInches) {
        this.physicalTagWidthInches = widthInches;
    }

    public void setMaxTagCount(int maxTagCount) {
        this.maxTagCount = maxTagCount;
    }

    public void init(boolean isRedAlliance) {
        if (isRedAlliance) {
            robot.limelight.pipelineSwitch(0);
        }
        else {
            robot.limelight.pipelineSwitch(1);
        }
        robot.limelight.start();
    }

    @Override
    public void periodic() {
        run();
    }

    public void run() {
        //updates limelight output
        LLResult result = robot.limelight.getLatestResult();
        tagDetected.clear();

        // Step 1: Reset cluster trackers (Zero GC Overhead)
        for (ClusterTracker tracker : clusterTrackers) {
            tracker.reset();
        }

        if (result != null && result.isValid()) {
            rawTx = result.getTx();
            List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();

            // Step 2: Single-pass tag processing with O(1) lookup
            for (LLResultTypes.FiducialResult fr : fiducialResults) {
                int tagID = fr.getFiducialId();
                tagDetected.add(tagID);

                if (tagID >= 0 && tagID < TAG_LOOKUP.length) {
                    TagMapping mapping = TAG_LOOKUP[tagID];
                    if (mapping != null) {
                        ClusterTracker tracker = clusterTrackers[mapping.cluster.ordinal()];
                        tracker.addTag(tagID, mapping.xOffset, fr.getTargetXDegrees(), fr.getTargetYDegrees(), fr.getTargetArea());
                    }
                }
            }

            // Step 3: Find facing cluster
            ClusterTracker bestTracker = null;
            int maxCount = 0;
            double highestAvgTy = -999.0;
            double maxAvgArea = -1.0;

            for (ClusterTracker tracker : clusterTrackers) {
                if (tracker.count > 0) {
                    double avgTy = tracker.sumTy / tracker.count;
                    double avgArea = tracker.sumArea / tracker.count;

                    if (tracker.count > maxCount ||
                            (tracker.count == maxCount && avgTy > highestAvgTy) ||
                            (tracker.count == maxCount && Math.abs(avgTy - highestAvgTy) < 0.1 && avgArea > maxAvgArea)) {

                        maxCount = tracker.count;
                        highestAvgTy = avgTy;
                        maxAvgArea = avgArea;
                        bestTracker = tracker;
                    }
                }
            }

            activeCluster = (bestTracker != null) ? bestTracker.cluster : null;

            // Step 4: Compute center angle and distance for active cluster
            if (bestTracker != null && bestTracker.count > 0) {
                int count = Math.min(bestTracker.count, bestTracker.tagBuffer.length);

                if (count >= 2) {
                    // Multi-tag pairwise 2D Exact Pinhole Trigonometry
                    double sumCenterTx = 0.0;
                    double sumDistance = 0.0;
                    int pairCount = 0;

                    for (int i = 0; i < count; i++) {
                        for (int j = i + 1; j < count; j++) {
                            ValidTagInfo t1 = bestTracker.tagBuffer[i];
                            ValidTagInfo t2 = bestTracker.tagBuffer[j];

                            double deltaX = t2.xOffset - t1.xOffset;
                            if (Math.abs(deltaX) > 0.001) {
                                double tx1Rad = Math.toRadians(t1.tx);
                                double tx2Rad = Math.toRadians(t2.tx);

                                double tanDiff = Math.tan(tx2Rad) - Math.tan(tx1Rad);
                                if (Math.abs(tanDiff) > 1e-4) {
                                    // Exact pinhole distance (inches)
                                    double pairDistance = deltaX / tanDiff;

                                    // Exact pinhole center angle
                                    double centerTan = (t2.xOffset * Math.tan(tx1Rad) - t1.xOffset * Math.tan(tx2Rad)) / deltaX;
                                    double centerTxPair = Math.toDegrees(Math.atan(centerTan));

                                    sumCenterTx += centerTxPair;
                                    sumDistance += pairDistance;
                                    pairCount++;
                                }
                            }
                        }
                    }

                    if (pairCount > 0) {
                        txToCenter = sumCenterTx / pairCount;
                        distanceToCenterInches = sumDistance / pairCount;
                        isCenterValid = true;
                    } else {
                        txToCenter = bestTracker.tagBuffer[0].tx;
                        distanceToCenterInches = 0.0;
                        isCenterValid = true;
                    }

                } else {
                    // Single-tag vertical ty angle trigonometry
                    ValidTagInfo tag = bestTracker.tagBuffer[0];

                    double angleRad = Math.toRadians(cameraPitchDegrees + tag.ty);
                    double tanAngle = Math.tan(angleRad);

                    if (-0.1 > tanAngle || tanAngle > 0.1) { // Valid non-zero vertical angle
                        double distanceInches = (targetHeightInches - cameraHeightInches) / tanAngle;
                        distanceToCenterInches = Math.abs(distanceInches);

                        double angularOffsetDegrees = Math.toDegrees(Math.atan2(tag.xOffset, distanceToCenterInches));
                        txToCenter = tag.tx - angularOffsetDegrees;
                    } else {
                        txToCenter = 0.0;
                    }
                    isCenterValid = true;
                }

                // Step 5: Transform camera-relative (tx, distance) to ROBOT CENTER coordinates
                if (isCenterValid && (distanceToCenterInches - clusterOffsetY) > 0.01) {
                    double txRad = Math.toRadians(txToCenter);

                    // 1. Target on AprilTag Wall in Camera Frame (+X = Forward, +Y = Left)
                    double xCamFwd  = distanceToCenterInches * Math.cos(txRad);
                    double yCamLeft = -distanceToCenterInches * Math.sin(txRad);

                    // 2. Target at Cell Opening (protruded forward by clusterOffsetY)
                    double xTargetFwd  = xCamFwd - clusterOffsetY;
                    double yTargetLeft = yCamLeft;

                    // 3. Target relative to ROBOT CENTER Frame (+X = Forward, +Y = Left)
                    double xRobotFwd  = xTargetFwd + cameraOffsetX;
                    double yRobotLeft = yTargetLeft + cameraOffsetY;

                    // 4. Angle and distance relative to Robot Center
                    distanceToCenterInches = Math.hypot(xRobotFwd, yRobotLeft);
                    txToCenter = Math.toDegrees(Math.atan2(-yRobotLeft, xRobotFwd));
                }
            } else if (!fiducialResults.isEmpty()) {
                // Fallback to raw tx if no tags match configured clusters
                txToCenter = rawTx;
                isCenterValid = true;
            } else {
                txToCenter = 0.0;
                isCenterValid = false;
            }
        } else {
            txToCenter = 0.0;
            isCenterValid = false;
        }
    }

    /**
     * Returns raw tx for primary tag.
     */
    public double getRawTx() {
        return rawTx;
    }

    /**
     * Horizontal angle (tx) in degrees from camera crosshair to active cluster CENTER.
     */
    public double getTxToCenter() {
        return txToCenter;
    }

    /**
     * Estimated horizontal distance in inches to target wall / active cluster center.
     */
    public double getDistanceToCenterInches() {
        return distanceToCenterInches;
    }

    /**
     * Returns the currently active facing cluster selected by vision.
     */
    public TagCluster getActiveCluster() {
        return activeCluster;
    }

    public boolean isCenterValid() {
        return isCenterValid;
    }

    public List<Integer> getTagDetected() {
        return tagDetected;
    }

    public boolean isTipped(double percentYield) {
        //percentYield -> is the threshold used to determine tipped condition
        // manual integer input between 0 - 100;

        //limiter
        if (percentYield > 100) percentYield = 100;
        if (percentYield <= 0) percentYield = 25;

        // condition
        double percentDetected = ((double) tagDetected.size() / maxTagCount) * 100;
        return percentDetected >= percentYield;
    }
}