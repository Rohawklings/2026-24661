package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class Limelight {
    private static final double NO_TAG = -999;        // sentinel kept from the old version
    private static final long MAX_STALENESS_MS = 150; // ignore results older than this
    private static final double MIN_VALID_RANGE_M = 0.01; // a failed pose solve comes back as ~0

    private final Limelight3A limelight;
    private LLResult result;

    // Tag IDs to measure distance to (the hive cell you shoot at).
    // Empty = use every tag the camera sees.
    private final Set<Integer> wantedIds = new HashSet<>();

    private int tagId, tagCount;
    private double dist, xFromTag, yFromTag, aFromTag;
    private double posX, posY, posZ; // first matching tag, camera space, meters

    public Limelight(HardwareMap hardwareMap, int pipeLine) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(pipeLine);   // NOTE: the old file then forced pipelineSwitch(1), ignoring this arg
        limelight.setPollRateHz(50);
        limelight.start();
        update();
    }

    /**
     * Only measure distance to these tag IDs. Call with no args to use every tag.
     */
    public void setWantedIds(int... ids) {
        wantedIds.clear();
        for (int id : ids) wantedIds.add(id);
    }

    public LLResult getLatestResult() {
        return limelight.getLatestResult();
    }

    public void update() {
        result = limelight.getLatestResult();

        tagId = -1;
        tagCount = 0;
        dist = NO_TAG;
        xFromTag = yFromTag = aFromTag = NO_TAG;
        posX = posY = posZ = NO_TAG;

        if (result == null || result.getStaleness() > MAX_STALENESS_MS) return;
        List<LLResultTypes.FiducialResult> frs = result.getFiducialResults();
        if (frs == null || frs.isEmpty()) return;

        double rangeSum = 0;
        int ranged = 0;

        for (LLResultTypes.FiducialResult fr : frs) {
            tagCount++;
            if (tagId == -1) tagId = fr.getFiducialId();
            Pose3D pose = fr.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position pos = pose.getPosition().toUnit(DistanceUnit.METER);
            double range = Math.sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
            if (range < MIN_VALID_RANGE_M) continue;

            if (ranged == 0) {
                posX = pos.x;
                posY = pos.y;
                posZ = pos.z;
            }
            rangeSum += range;
            ranged++;
        }

        xFromTag = result.getTx();
        yFromTag = result.getTy();
        aFromTag = result.getTa();

        if (ranged > 0) {
            dist = rangeSum / ranged; // meters, averaged over matching tags
        }
    }

    public int getTagID() {
        update();
        return tagId;
    }

    /**
     * Number of matching tags seen in the latest result.
     */
    public int getTagCount() {
        update();
        return tagCount;
    }

    /**
     * Straight-line camera-to-tag distance in METERS (-999 if none).
     */
    public double getDistance() {
        update();
        return dist;
    }

    /**
     * Horizontal (ground) distance in meters, if your shot math wants that instead.
     * Heights in meters: tag center height and lens height.
     */
    public double getHorizontalDistance(double tagCenterHeightM, double lensHeightM) {
        update();
        if (dist == NO_TAG) return NO_TAG;
        double dh = tagCenterHeightM - lensHeightM;
        return Math.sqrt(Math.max(0, dist * dist - dh * dh));
    }

    /**
     * {x, y, z} of the first matching tag in camera space, meters. For telemetry / finding the forward axis.
     */
    public double[] getTagPositionM() {
        update();
        return new double[]{posX, posY, posZ};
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

    public void switchPipeline(int pipeline) {
        limelight.pipelineSwitch(pipeline);
    }
}