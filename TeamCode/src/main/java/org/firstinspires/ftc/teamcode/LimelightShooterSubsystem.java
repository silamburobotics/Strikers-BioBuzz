package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * Unified Vision Subsystem supporting both Limelight 3A and Logitech C270 Webcams.
 * Automatically detects whichever camera is connected to the robot.
 * Provides AprilTag tracking, alliance filtering, distance calculation,
 * turret auto-aim angles, dynamic flywheel RPMs, and hood/shifter servo positioning.
 */
@Config
public class LimelightShooterSubsystem {

    public enum CameraType {
        NONE,
        LIMELIGHT_3A,
        LOGITECH_C270
    }

    public static String CAMERA_SELECTION = "AUTO"; // "AUTO" = Auto-detect based on connected hardware, or force "LIMELIGHT" / "C270"

    // Configuration Constants
    public static int APRILTAG_PIPELINE_INDEX = 0;
    public static double LIMELIGHT_LENS_HEIGHT_INCHES = 12.0;
    public static double TARGET_CENTER_HEIGHT_INCHES = 36.0;
    public static double LIMELIGHT_MOUNT_ANGLE_DEG = 45.0;     // 45 degree upward camera mounting pitch angle
    public static int DESIRED_TAG_ID = -1;                 // -1 = lock the tag nearest the center; set e.g. 31 to ONLY ever use that tag (Limelight)

    // Limelight data freshness / distance (ported from Warriors)
    public static long MAX_RESULT_STALENESS_MS = 100;      // ignore Limelight results older than this
    public static double LOST_TARGET_HOLD_MS = 300.0;      // keep the last target this long after it disappears
    public static boolean USE_3D_DISTANCE = true;          // true = Limelight 3D tag pose (straight-line range); false = mount-angle trig
    public static double MIN_DISTANCE_IN = 12.0;
    public static double MAX_DISTANCE_IN = 144.0;

    public static double TURRET_AUTO_AIM_GAIN = 0.8;       // Fraction of the tag error corrected per loop (was 0.35). Lower if it oscillates
    public static double TURRET_AIM_OFFSET_DEG = 0.0;      // Horizontal offset angle (in degrees) from AprilTag center to target basket
    public static double AIM_DEADBAND_DEG = 1.5;           // Deadband tolerance (1.5°) to prevent hunting/jitter
    public static double TURRET_MIN_ANGLE_DEG = -90.0;
    public static double TURRET_MAX_ANGLE_DEG = 90.0;

    // Ball Type Flywheel RPM Curves (Pollen = Smaller Ball, Nectar = Bigger Ball)
    public static double POLLEN_BASE_RPM = 2150.0;         // Base RPM for Pollen (Smaller ball)
    public static double POLLEN_RPM_SLOPE = 6.0;           // RPM increase per inch of distance (6 RPM/inch)
    public static double NECTAR_BASE_RPM = 2320.0;         // Base RPM for Nectar (Bigger ball)
    public static double NECTAR_RPM_SLOPE = 6.0;           // RPM increase per inch of distance (6 RPM/inch)

    public static double FLYWHEEL_MIN_RPM = 2000.0;
    public static double FLYWHEEL_MAX_RPM = 4500.0;

    public static double SHIFTER_OPEN_POSITION = 0.25;
    public static double SHIFTER_CLOSED_POSITION = 0.95;

    // Alliance AprilTag Filtering Constants
    // Blue Alliance Tags: Left (39, 40), Right (43, 44)
    // Red Alliance Tags: Left (31, 32), Right (35, 36)
    public static final int[] BLUE_TAG_IDS = {39, 40, 43, 44};
    public static final int[] RED_TAG_IDS = {31, 32, 35, 36};

    // Camera Hardware & Types
    private CameraType activeCameraType = CameraType.NONE;
    private Limelight3A limelight;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;

    // State Variables
    private boolean targetVisible = false;
    private double tx = 0.0;
    private double ty = 0.0;
    private double calculatedDistanceInches = 0.0;
    private int detectedTagId = -1;
    private String tagsSeenSummary = "None";

    // Tag-set midpoint state (used only by autos that aim between the LEFT and RIGHT tag sets; teleop is not affected)
    private double leftSetTxSum = 0.0, rightSetTxSum = 0.0;
    private int leftSetCount = 0, rightSetCount = 0;

    // Target Lock-On State
    private int lockedTagId = -1;
    private boolean targetLocked = false;
    private final ElapsedTime sinceTargetSeen = new ElapsedTime();
    private double lastPoseDistanceIn = Double.NaN; // raw 3D range of the last matched tag (NaN = no 3D pose), for telemetry
    private double lastTrigDistanceIn = Double.NaN; // raw angle-based distance of the last matched tag, for telemetry
    private long lastStalenessMs = -1;     // age of the newest Limelight result in ms (-1 = none), for telemetry
    private boolean holdingLostTarget = false; // true while targetVisible is only a brief hold (no fresh data)

    public LimelightShooterSubsystem(HardwareMap hardwareMap) {
        activeCameraType = CameraType.NONE;

        boolean allowLimelight = !CAMERA_SELECTION.equalsIgnoreCase("C270");
        boolean allowC270 = !CAMERA_SELECTION.equalsIgnoreCase("LIMELIGHT");

        // 1. Initialize Limelight 3A (for Robot A)
        if (allowLimelight) {
            try {
                limelight = hardwareMap.get(Limelight3A.class, "limelight");
            } catch (Exception ignored) {
                limelight = null;
            }

            if (limelight == null) {
                List<Limelight3A> limelights = hardwareMap.getAll(Limelight3A.class);
                if (limelights != null && !limelights.isEmpty()) {
                    limelight = limelights.get(0);
                }
            }

            if (limelight != null) {
                try {
                    limelight.pipelineSwitch(APRILTAG_PIPELINE_INDEX);
                    limelight.start();
                    activeCameraType = CameraType.LIMELIGHT_3A;
                    if (StrikersConfig.DASHBOARD_ENABLED) FtcDashboard.getInstance().startCameraStream(limelight, 15);
                } catch (Exception ignored) {
                    limelight = null;
                }
            }
        }

        // 2. Initialize Logitech C270 Webcam (for Robot B)
        if (activeCameraType == CameraType.NONE && allowC270) {
            WebcamName webcamName = null;
            try {
                webcamName = hardwareMap.get(WebcamName.class, "Webcam 1");
            } catch (Exception ignored) {
                List<WebcamName> webcams = hardwareMap.getAll(WebcamName.class);
                if (webcams != null && !webcams.isEmpty()) {
                    webcamName = webcams.get(0);
                }
            }

            if (webcamName != null) {
                try {
                    aprilTagProcessor = new AprilTagProcessor.Builder()
                            .setDrawTagID(true)
                            .setDrawTagOutline(true)
                            .setDrawAxes(true)
                            .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                            .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                            .build();

                    visionPortal = new VisionPortal.Builder()
                            .setCamera(webcamName)
                            .setCameraResolution(new Size(640, 480))
                            .addProcessor(aprilTagProcessor)
                            .enableLiveView(true)
                            .setAutoStopLiveView(true)
                            .build();

                    activeCameraType = CameraType.LOGITECH_C270;
                    if (StrikersConfig.DASHBOARD_ENABLED) FtcDashboard.getInstance().startCameraStream(visionPortal, 15);
                } catch (Exception ignored) {
                    visionPortal = null;
                    aprilTagProcessor = null;
                    activeCameraType = CameraType.NONE;
                }
            }
        }
    }

    /**
     * Checks if a given AprilTag ID or metadata belongs to the specified alliance.
     * Blue Alliance Tags: 39, 40, 43, 44 (or Audience/Backdrop Tags 1, 2, 3, 11, 12, 13)
     * Red Alliance Tags: 31, 32, 35, 36 (or Audience/Backdrop Tags 4, 5, 6, 14, 15, 16)
     */
    public static boolean isAllianceTag(int tagId, boolean isRedAlliance) {
        if (isRedAlliance) {
            return tagId == 31 || tagId == 32 || tagId == 35 || tagId == 36;
        } else {
            return tagId == 39 || tagId == 40 || tagId == 43 || tagId == 44;
        }
    }

    public static boolean isAllianceTag(int tagId, AprilTagMetadata metadata, boolean isRedAlliance) {
        if (metadata != null && metadata.name != null) {
            String name = metadata.name.toUpperCase();
            if (isRedAlliance && name.contains("RED")) return true;
            if (!isRedAlliance && name.contains("BLUE")) return true;
        }
        return isAllianceTag(tagId, isRedAlliance);
    }

    /**
     * Resets the target lock-on state to allow acquiring a new AprilTag.
     */
    public void resetLock() {
        lockedTagId = -1;
        targetLocked = false;
        targetVisible = false;
        holdingLostTarget = false;
    }

    /**
     * Polls the active camera (Limelight 3A or Logitech C270) for the latest frame results,
     * filtered strictly by the active alliance tag set.
     * Automatically locks onto detected target tags and maintains lock stability.
     */
    public void update(boolean isRedAlliance) {
        targetVisible = false;
        leftSetTxSum = 0.0; rightSetTxSum = 0.0; leftSetCount = 0; rightSetCount = 0;

        if (activeCameraType == CameraType.LIMELIGHT_3A) {
            updateLimelight(isRedAlliance);
        } else if (activeCameraType == CameraType.LOGITECH_C270) {
            updateLogitechC270(isRedAlliance);
        }

        // Persistence handling if tag is briefly lost in current frame (time-based hold)
        holdingLostTarget = false;
        if (targetVisible) {
            sinceTargetSeen.reset();
        } else {
            if (targetLocked && sinceTargetSeen.milliseconds() < LOST_TARGET_HOLD_MS) {
                targetVisible = true; // Retain target lock and distance during brief occlusion
                holdingLostTarget = true; // turret holds still: tx is old data
            } else {
                targetLocked = false;
                lockedTagId = -1;
                detectedTagId = -1;
                tx = 0.0;
                ty = 0.0;
            }
        }
    }

    /**
     * Limelight 3A polling implementation.
     */
    private void updateLimelight(boolean isRedAlliance) {
        LLResult result = (limelight != null) ? limelight.getLatestResult() : null;
        lastStalenessMs = (result != null) ? result.getStaleness() : -1;

        if (result != null && result.isValid() && result.getStaleness() <= MAX_RESULT_STALENESS_MS) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

            if (fiducials != null && !fiducials.isEmpty()) {
                LLResultTypes.FiducialResult matchedFiducial = null;

                // 0. Collect the horizontal angle of every visible tag in the LEFT and RIGHT sets (for the midpoint aim)
                for (LLResultTypes.FiducialResult fiducial : fiducials) {
                    addSetTx(fiducial.getFiducialId(), isRedAlliance, fiducial.getTargetXDegrees());
                }

                // 1. Lock persistence
                if (lockedTagId != -1 && isAllianceTag(lockedTagId, isRedAlliance)) {
                    for (LLResultTypes.FiducialResult fiducial : fiducials) {
                        if (fiducial.getFiducialId() == lockedTagId) {
                            matchedFiducial = fiducial;
                            break;
                        }
                    }
                }

                // 2. Lock acquisition - only when NOT locked. If the locked tag flickers out of this frame we hold
                //    the lock (see update()) instead of jumping to the other tag, which made the turret swap between 31 and 32.
                if (matchedFiducial == null && lockedTagId == -1) {
                    double bestTx = Double.MAX_VALUE;
                    for (LLResultTypes.FiducialResult fiducial : fiducials) {
                        int fid = fiducial.getFiducialId();
                        if (isAllianceTag(fid, isRedAlliance) && (DESIRED_TAG_ID < 0 || fid == DESIRED_TAG_ID)) {
                            double absTx = Math.abs(fiducial.getTargetXDegrees());
                            if (absTx < bestTx) {
                                bestTx = absTx;
                                matchedFiducial = fiducial;
                            }
                        }
                    }
                }

                // 3. Process matched tag
                if (matchedFiducial != null) {
                    targetVisible = true;
                    targetLocked = true;
                    lockedTagId = matchedFiducial.getFiducialId();
                    detectedTagId = lockedTagId;
                    tx = matchedFiducial.getTargetXDegrees();
                    ty = matchedFiducial.getTargetYDegrees();

                    lastPoseDistanceIn = USE_3D_DISTANCE ? distanceFromPose(matchedFiducial) : Double.NaN;
                    lastTrigDistanceIn = distanceFromTrig(ty);
                    double distance = Double.isNaN(lastPoseDistanceIn) ? lastTrigDistanceIn : lastPoseDistanceIn;
                    if (!Double.isNaN(distance)) {
                        calculatedDistanceInches = Range.clip(distance, MIN_DISTANCE_IN, MAX_DISTANCE_IN);
                    }
                }
            }
        }
    }

    /** Straight-line camera-to-tag range from the Limelight 3D pose, or NaN if the pipeline gives no pose. */
    private static double distanceFromPose(LLResultTypes.FiducialResult f) {
        try {
            Pose3D pose = f.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) return Double.NaN;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            double range = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            return range > 0.0 ? range : Double.NaN; // all zeros = 3D not enabled in the pipeline
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    /** Floor distance from the mount height and angle, or NaN if the geometry is invalid. */
    private static double distanceFromTrig(double tyDeg) {
        double tan = Math.tan(Math.toRadians(LIMELIGHT_MOUNT_ANGLE_DEG + tyDeg));
        if (tan <= 0) return Double.NaN;
        return (TARGET_CENTER_HEIGHT_INCHES - LIMELIGHT_LENS_HEIGHT_INCHES) / tan;
    }

    /**
     * Logitech C270 Webcam (FTC VisionPortal & AprilTagProcessor) polling implementation.
     */
    private void updateLogitechC270(boolean isRedAlliance) {
        if (aprilTagProcessor == null) return;

        List<AprilTagDetection> currentDetections = aprilTagProcessor.getDetections();

        if (currentDetections != null && !currentDetections.isEmpty()) {
            AprilTagDetection matchedDetection = null;
            int matchedTagId = -1;

            // Track all seen tag IDs in frame for telemetry
            StringBuilder seenTags = new StringBuilder();

            // 1. Lock persistence
            if (lockedTagId != -1) {
                for (AprilTagDetection detection : currentDetections) {
                    if (detection == null) continue;

                    int tagId = -1;
                    AprilTagMetadata meta = null;

                    if (detection instanceof AprilTagSingleDetection) {
                        AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                        tagId = single.id;
                        meta = single.metadata;
                    } else if (detection instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                        if (cluster.metadata != null && cluster.metadata.name != null) {
                            String name = cluster.metadata.name.toUpperCase();
                            if (name.contains("RED")) tagId = 34;
                            else if (name.contains("BLUE")) tagId = 38;
                            else tagId = 34;
                        } else {
                            tagId = 34;
                        }
                    }

                    if (tagId != -1) {
                        if (seenTags.length() > 0) seenTags.append(", ");
                        seenTags.append("#").append(tagId);

                        if (tagId == lockedTagId && isAllianceTag(tagId, meta, isRedAlliance)) {
                            matchedDetection = detection;
                            matchedTagId = tagId;
                            break;
                        }
                    }
                }
            }

            // 2. Lock acquisition - only when NOT locked (a flicker holds the lock instead of switching tags)
            if (matchedDetection == null && lockedTagId == -1) {
                double bestBearing = Double.MAX_VALUE;
                for (AprilTagDetection detection : currentDetections) {
                    if (detection == null) continue;

                    int tagId = -1;
                    AprilTagMetadata meta = null;

                    if (detection instanceof AprilTagSingleDetection) {
                        AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                        tagId = single.id;
                        meta = single.metadata;
                    } else if (detection instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                        if (cluster.metadata != null && cluster.metadata.name != null) {
                            String name = cluster.metadata.name.toUpperCase();
                            if (name.contains("RED")) tagId = 34;
                            else if (name.contains("BLUE")) tagId = 38;
                            else tagId = 34;
                        } else {
                            tagId = 34;
                        }
                    }

                    if (tagId != -1) {
                        if (seenTags.indexOf("#" + tagId) < 0) {
                            if (seenTags.length() > 0) seenTags.append(", ");
                            seenTags.append("#").append(tagId);
                        }

                        if (isAllianceTag(tagId, meta, isRedAlliance)) {
                            double bearing = (detection.ftcPose != null) ? detection.ftcPose.bearing : 0.0;
                            double absBearing = Math.abs(bearing);
                            if (absBearing < bestBearing) {
                                bestBearing = absBearing;
                                matchedDetection = detection;
                                matchedTagId = tagId;
                            }
                        }
                    }
                }
            }

            tagsSeenSummary = seenTags.length() > 0 ? seenTags.toString() : "None";

            // Collect the horizontal angle of every visible tag in the LEFT and RIGHT sets (for the midpoint aim)
            for (AprilTagDetection detection : currentDetections) {
                if (detection instanceof AprilTagSingleDetection && detection.ftcPose != null) {
                    addSetTx(((AprilTagSingleDetection) detection).id, isRedAlliance, detection.ftcPose.bearing);
                }
            }

            // 3. Process matched tag
            if (matchedDetection != null) {
                targetVisible = true;
                targetLocked = true;
                lockedTagId = matchedTagId;
                detectedTagId = lockedTagId;

                if (matchedDetection.ftcPose != null) {
                    tx = matchedDetection.ftcPose.bearing;     // Horizontal angle offset in degrees
                    ty = matchedDetection.ftcPose.elevation;   // Elevation angle in degrees
                    calculatedDistanceInches = Range.clip(matchedDetection.ftcPose.range, MIN_DISTANCE_IN, MAX_DISTANCE_IN); // 3D Distance in inches
                }
            }
        } else {
            tagsSeenSummary = "None";
        }
    }

    /**
     * Default update method (defaults to Blue Alliance).
     */
    public void update() {
        update(false);
    }

    /** Age (ms) of the newest Limelight result, or -1 if there is none. If this is often above MAX_RESULT_STALENESS_MS, results get dropped. */
    public long getLastStalenessMs() {
        return lastStalenessMs;
    }

    /** Raw (unclipped) 3D range in inches from the last matched Limelight tag, or -1 if the pipeline gave no 3D pose. */
    public double getPoseDistanceIn() {
        return Double.isNaN(lastPoseDistanceIn) ? -1.0 : lastPoseDistanceIn;
    }

    /** Raw (unclipped) angle-based distance in inches from the last matched Limelight tag, or -1 if invalid. */
    public double getTrigDistanceIn() {
        return Double.isNaN(lastTrigDistanceIn) ? -1.0 : lastTrigDistanceIn;
    }

    public CameraType getCameraType() {
        return activeCameraType;
    }

    public String getCameraName() {
        switch (activeCameraType) {
            case LIMELIGHT_3A:
                return "Limelight 3A";
            case LOGITECH_C270:
                return "Logitech C270 Webcam";
            default:
                return "NONE (No Camera Detected)";
        }
    }

    public boolean isLimelightConnected() {
        return activeCameraType == CameraType.LIMELIGHT_3A;
    }

    public boolean isCameraConnected() {
        return activeCameraType != CameraType.NONE;
    }

    public boolean isTargetVisible() {
        return targetVisible;
    }

    public String getTagsSeenSummary() {
        return tagsSeenSummary;
    }

    public boolean isTargetLocked() {
        return targetLocked && targetVisible;
    }

    public int getLockedTagId() {
        return lockedTagId;
    }

    public boolean isAimed() {
        return targetVisible && Math.abs(getTxError()) <= AIM_DEADBAND_DEG;
    }

    public double getTx() {
        return tx;
    }

    public double getTxError() {
        return tx - TURRET_AIM_OFFSET_DEG;
    }

    public double getTy() {
        return ty;
    }

    public double getCalculatedDistanceInches() {
        return calculatedDistanceInches;
    }

    public int getDetectedTagId() {
        return detectedTagId;
    }

    private static boolean isLeftSetTag(int id, boolean isRedAlliance) {
        return isRedAlliance ? (id == 31 || id == 32) : (id == 39 || id == 40);
    }

    private static boolean isRightSetTag(int id, boolean isRedAlliance) {
        return isRedAlliance ? (id == 35 || id == 36) : (id == 43 || id == 44);
    }

    private void addSetTx(int id, boolean isRedAlliance, double txDeg) {
        if (isLeftSetTag(id, isRedAlliance)) {
            leftSetTxSum += txDeg;
            leftSetCount++;
        } else if (isRightSetTag(id, isRedAlliance)) {
            rightSetTxSum += txDeg;
            rightSetCount++;
        }
    }

    /** True when the current frame shows at least one tag from the LEFT set AND one from the RIGHT set. */
    public boolean hasBothTagSets() {
        return leftSetCount > 0 && rightSetCount > 0;
    }

    /** Horizontal angle (deg) of the point halfway between the LEFT set and the RIGHT set. Only valid if hasBothTagSets(). */
    public double getMidpointTx() {
        if (!hasBothTagSets()) return 0.0;
        double left = leftSetTxSum / leftSetCount;
        double right = rightSetTxSum / rightSetCount;
        return (left + right) / 2.0;
    }

    /** Which tag sets the current frame shows, for telemetry. */
    public String getTagSetSummary() {
        return "L" + leftSetCount + " R" + rightSetCount;
    }

    /**
     * Turret target angle that points between the two tag sets. Same gain, deadband and limits as getTurretTargetAngle.
     * Returns the current angle unchanged if both sets are not visible.
     */
    public double getTurretTargetAngleToMidpoint(double currentTurretAngleDeg) {
        if (!hasBothTagSets() || holdingLostTarget) return currentTurretAngleDeg;
        double errorTx = getMidpointTx() - TURRET_AIM_OFFSET_DEG;
        if (Math.abs(errorTx) <= AIM_DEADBAND_DEG) return currentTurretAngleDeg;
        double desired = currentTurretAngleDeg - (errorTx * TURRET_AUTO_AIM_GAIN);
        return Range.clip(desired, TURRET_MIN_ANGLE_DEG, TURRET_MAX_ANGLE_DEG);
    }

    /**
     * Calculates the new target angle for the turret to align with the target shooting area,
     * offset relative to the AprilTag center, constrained to soft limits [-90°, +90°].
     */
    public double getTurretTargetAngle(double currentTurretAngleDeg) {
        double errorTx = getTxError();
        if (!targetVisible || holdingLostTarget || Math.abs(errorTx) <= AIM_DEADBAND_DEG) {
            return currentTurretAngleDeg;
        }
        double desiredTurretAngle = currentTurretAngleDeg - (errorTx * TURRET_AUTO_AIM_GAIN);
        return Range.clip(desiredTurretAngle, TURRET_MIN_ANGLE_DEG, TURRET_MAX_ANGLE_DEG);
    }

    /**
     * Calculates required flywheel RPM dynamically based on AprilTag distance, ball type, and custom base RPM:
     * - isNectarMode = false (Pollen / Smaller Ball)
     * - isNectarMode = true (Nectar / Bigger Ball)
     */
    public double getFlywheelTargetRPM(boolean isNectarMode, double customBaseRPM) {
        if (!targetVisible || calculatedDistanceInches <= 0) {
            return customBaseRPM;
        }
        double slope = isNectarMode ? NECTAR_RPM_SLOPE : POLLEN_RPM_SLOPE;
        double calculatedRPM = customBaseRPM + (slope * calculatedDistanceInches);
        return Range.clip(calculatedRPM, FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
    }

    public double getFlywheelTargetRPM(boolean isNectarMode) {
        double baseRPM = isNectarMode ? NECTAR_BASE_RPM : POLLEN_BASE_RPM;
        return getFlywheelTargetRPM(isNectarMode, baseRPM);
    }

    /**
     * Calculates required shifter/hood servo position dynamically based on distance to the AprilTag.
     */
    public double getShifterTargetPosition() {
        if (!targetVisible || calculatedDistanceInches <= 0) return SHIFTER_CLOSED_POSITION;
        double minDistance = 24.0;
        double maxDistance = 120.0;
        double normDistance = Range.clip((calculatedDistanceInches - minDistance) / (maxDistance - minDistance), 0.0, 1.0);
        return SHIFTER_CLOSED_POSITION - normDistance * (SHIFTER_CLOSED_POSITION - SHIFTER_OPEN_POSITION);
    }

    private boolean cameraActive = true;

    public boolean isCameraActive() {
        return cameraActive;
    }

    /**
     * Fully idles / resumes the vision pipeline to save CPU while auto-align is not in use:
     * Dashboard stream, C270 live view and AprilTag processing (or Limelight pause/resume).
     * While idle, no target is reported.
     */
    public void setCameraActive(boolean active) {
        if (active == cameraActive) return;
        cameraActive = active;
        try {
            if (active) {
                if (limelight != null) limelight.start(); // start() resumes polling after pause()
                if (visionPortal != null) {
                    visionPortal.setProcessorEnabled(aprilTagProcessor, true);
                    visionPortal.resumeLiveView();
                }
                if (activeCameraType == CameraType.LIMELIGHT_3A && limelight != null) {
                    if (StrikersConfig.DASHBOARD_ENABLED) FtcDashboard.getInstance().startCameraStream(limelight, 15);
                } else if (activeCameraType == CameraType.LOGITECH_C270 && visionPortal != null) {
                    if (StrikersConfig.DASHBOARD_ENABLED) FtcDashboard.getInstance().startCameraStream(visionPortal, 15);
                }
            } else {
                FtcDashboard.getInstance().stopCameraStream();
                if (visionPortal != null) {
                    visionPortal.stopLiveView();
                    visionPortal.setProcessorEnabled(aprilTagProcessor, false);
                }
                if (limelight != null) limelight.pause();
                resetLock();
            }
        } catch (Exception ignored) {}
    }

    /**
     * Stops Limelight 3A / VisionPortal on OpMode shutdown.
     */
    public void stop() {
        try {
            FtcDashboard.getInstance().stopCameraStream();
        } catch (Exception ignored) {}

        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Exception ignored) {}
        }
        if (visionPortal != null) {
            try {
                visionPortal.close();
            } catch (Exception ignored) {}
        }
    }
}
