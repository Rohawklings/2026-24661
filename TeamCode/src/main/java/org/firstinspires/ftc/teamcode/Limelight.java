package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashSet;
import java.util.Set;

public class Limelight {

    private static final double NO_TAG = -999;
    private static final long MAX_STALENESS_MS = 150;
    private static final double INCH_TO_METER = 0.0254;

    private final Limelight3A limelight;
    private LLResult result;

    // Cluster IDs: 30, 34, 38, 42.
    // Empty = accept every cluster.
    private final Set<Integer> wantedIds = new HashSet<>();

    // Script configuration
    private int allianceCode = 2; // 0 = any, 1 = blue, 2 = red
    private double cameraPitchDeg = 30.0;

    private int tagId = -1;
    private int tagCount = 0;

    private double dist = NO_TAG;
    private double xFromTag = NO_TAG;
    private double yFromTag = NO_TAG;
    private double aFromTag = NO_TAG;

    // Camera coordinates in meters:
    // X = right, Y = down, Z = forward.
    private double posX = NO_TAG;
    private double posY = NO_TAG;
    private double posZ = NO_TAG;

    public Limelight(HardwareMap hardwareMap, int pipeLine) {

        limelight = hardwareMap.get(
                Limelight3A.class, "limelight"
        );

        limelight.setPollRateHz(50);
        limelight.pipelineSwitch(pipeLine);
        limelight.start();

        updateScriptInputs();
        update();
    }

    /**
     * Configure the script's alliance filter.
     *
     * 0 = Any
     * 1 = Blue
     * 2 = Red
     */
    public void setAlliance(int alliance) {

        if (alliance < 0 || alliance > 2) {
            throw new IllegalArgumentException("Alliance must be 0, 1, or 2");
        }

        allianceCode = alliance;
        updateScriptInputs();
    }

    /**
     * Set the camera's upward/downward mounting angle.
     * Positive = tilted upward.
     */
    public void setCameraPitch(double degrees) {
        cameraPitchDeg = degrees;
        updateScriptInputs();
    }

    private void updateScriptInputs() {

        // llrobot[0] = 1: use robot-provided settings
        // llrobot[1] = alliance
        // llrobot[2] = camera pitch
        limelight.updatePythonInputs(
                new double[]{
                        1,
                        allianceCode,
                        cameraPitchDeg
                }
        );
    }

    /**
     * Only accept these cluster IDs.
     * Call with no arguments to accept every cluster.
     */
    public void setWantedIds(int... ids) {

        wantedIds.clear();

        for (int id : ids) {
            wantedIds.add(id);
        }
    }

    public LLResult getLatestResult() {
        return limelight.getLatestResult();
    }

    /**
     * Read and translate the Python SnapScript output.
     */
    public void update() {

        result = limelight.getLatestResult();

        // Reset previous measurements.
        tagId = -1;
        tagCount = 0;

        dist = NO_TAG;
        xFromTag = NO_TAG;
        yFromTag = NO_TAG;
        aFromTag = NO_TAG;

        posX = NO_TAG;
        posY = NO_TAG;
        posZ = NO_TAG;

        if (result == null ||
                result.getStaleness() > MAX_STALENESS_MS) {
            return;
        }

        // Get the custom Python output.
        double[] output = result.getPythonOutput();

        if (output == null || output.length < 8) {
            return;
        }

        int clusterId = (int) output[0];
        int numberOfTags = (int) output[1];

        // Script returns -1 when no cluster is visible.
        if (clusterId < 0 || numberOfTags <= 0) {
            return;
        }

        // Apply optional Java-side cluster filtering.
        if (!wantedIds.isEmpty() && !wantedIds.contains(clusterId)) {
            return;
        }

        double rangeInches = output[2];
        double bearingDeg = -output[3];
        double heightInches = output[4];
        double elevationDeg = output[5];

        // Reject invalid measurements.
        if (!Double.isFinite(rangeInches) ||
                !Double.isFinite(bearingDeg) ||
                !Double.isFinite(heightInches) ||
                !Double.isFinite(elevationDeg) ||
                rangeInches <= 0) {
            return;
        }

        tagId = clusterId;
        tagCount = numberOfTags;

        // Preserve the old TX/TY-style interface.
        xFromTag = bearingDeg;
        yFromTag = elevationDeg;

        // TA remains the Limelight target area.
        aFromTag = result.getTa();

        // Convert cluster position to camera coordinates.
        double bearingRad = Math.toRadians(bearingDeg);

        double rightInches =
                -rangeInches * Math.sin(bearingRad);

        double forwardInches =
                rangeInches * Math.cos(bearingRad);

        // Camera coordinates: positive Y points down.
        double downInches = -heightInches;

        posX = rightInches * INCH_TO_METER;
        posY = downInches * INCH_TO_METER;
        posZ = forwardInches * INCH_TO_METER;

        // Preserve old getDistance() semantics:
        // straight-line camera-to-cluster distance.
        dist = Math.sqrt(
                rangeInches * rangeInches +
                        heightInches * heightInches
        ) * INCH_TO_METER;
    }

    public int getTagID() {
        update();
        return tagId;
    }

    public int getTagCount() {
        update();
        return tagCount;
    }

    /**
     * Straight-line camera-to-cluster distance in meters.
     */
    public double getDistance() {
        update();
        return dist;
    }

    /**
     * Horizontal ground distance in meters.
     */
    public double getHorizontalDistance(
            double tagCenterHeightM,
            double lensHeightM) {

        update();

        if (dist == NO_TAG) return NO_TAG;

        double dh = tagCenterHeightM - lensHeightM;

        return Math.sqrt(
                Math.max(0, dist * dist - dh * dh)
        );
    }

    /**
     * Cluster center in camera coordinates, meters.
     */
    public double[] getTagPositionM() {

        update();

        return new double[]{
                posX, posY, posZ
        };
    }

    public double getxFromTag() {
        update();
        return xFromTag;
    }

    public double getyFromTag() {
        update();
        return yFromTag;
    }

    public double getaFromTag() {
        update();
        return aFromTag;
    }

    /**
     * Get TX, TY and TA from one consistent camera result.
     * Returns null if no valid cluster is visible.
     */
    public double[] getAimReading() {

        update();

        if (tagId < 0) {
            return null;
        }

        return new double[]{
                xFromTag,
                yFromTag,
                aFromTag
        };
    }

    public void switchPipeline(int pipeline) {
        limelight.pipelineSwitch(pipeline);
    }
}