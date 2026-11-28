package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * AprilTag vision for the BIOBUZZ baskets.
 *
 * Each basket face is an AprilTag cluster. The "up" basket is the cluster with the highest
 * pitch-corrected height, with hysteresis so the aim point does not flicker when both baskets are visible.
 * Camera is mounted on the turret, so bearing reported here is the turret error.
 *
 * Call init() once, update() once per loop, and close() when done.
 */
public class Vision {

    private static final String CAMERA_NAME = "Webcam 1";

    // Web parameter keys
    private static final String P_CAM_HEIGHT = "cam_height_in";
    private static final String P_CAM_PITCH_UP = "cam_pitch_up_deg";
    private static final String P_FX = "fx";
    private static final String P_FY = "fy";
    private static final String P_CX = "cx";
    private static final String P_CY = "cy";
    private static final String P_EXPOSURE_MS = "exposure_ms";
    private static final String P_GAIN = "gain";
    private static final String P_UP_HYST_IN = "up_hysteresis_in";
    private static final String P_UP_HYST_MS = "up_hysteresis_ms";
    private static final String P_STALE_MS = "stale_ms";

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private WebInterface web;

    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime exposureTimer = new ElapsedTime();

    // Optional alliance filter (cluster shortNames). Empty means accept all.
    private String[] allowedClusters = new String[0];

    // Manual exposure state: 0 = waiting for STREAMING, 1 = mode set, 2 = done (or gave up)
    private int exposureStage = 0;
    private String exposureStatus = "pending";

    // Up-basket hysteresis state
    private String upName = null;
    private String challengerName = null;
    private double challengerSinceMs = 0;

    // Last valid target
    private boolean haveTarget = false;
    private double lastSeenMs = -1;
    private String targetName = "";
    private double bearingDeg = 0;
    private double horizDistIn = 0;
    private double heightIn = 0;

    // Frame tracking: update() runs faster than the camera, so only a changed frame refreshes the target.
    private long lastFrameNanos = 0;
    private boolean newFrame = false;

    private String clusterNamesSeen = "";

    /** Simple holder for one candidate target, extracted from a detection. */
    private static class Candidate {
        String name;
        double bearingDeg;
        double horizDistIn;
        double heightIn;
        long frameNanos;
    }

    /**
     * Registers web parameters, builds the AprilTag processor and the VisionPortal.
     * Camera intrinsics are read from web params once, here.
     */
    public void init(HardwareMap hw, WebInterface web) {
        this.web = web;

        // Register tunable parameters (ignored by WebInterface if called after the server starts).
        if (web != null) {
            web.addParameter(P_CAM_HEIGHT, 10.0, 40.0, 0.0);      // TODO: measure camera height above floor
            web.addParameter(P_CAM_PITCH_UP, 0.0, 60.0, -30.0);   // camera tilt UP from horizontal, degrees
            web.addParameter(P_FX, 0.0, 2000.0, 0.0);             // 0 = use SDK default calibration
            web.addParameter(P_FY, 0.0, 2000.0, 0.0);
            web.addParameter(P_CX, 0.0, 1280.0, 0.0);
            web.addParameter(P_CY, 0.0, 1024.0, 0.0);
            web.addParameter(P_EXPOSURE_MS, 5.0, 33.0, 1.0);
            web.addParameter(P_GAIN, 200.0, 500.0, 0.0);
            web.addParameter(P_UP_HYST_IN, 3.0, 20.0, 0.0);
            web.addParameter(P_UP_HYST_MS, 150.0, 1000.0, 0.0);
            web.addParameter(P_STALE_MS, 200.0, 2000.0, 0.0);
        }

        // Camera height and tilt are applied in toCandidate(); ftcPose stays in the camera frame.
        AprilTagProcessor.Builder procBuilder = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);

        double fx = param(P_FX, 0.0);
        double fy = param(P_FY, 0.0);
        if (fx > 0 && fy > 0) {
            procBuilder.setLensIntrinsics(fx, fy, param(P_CX, 0.0), param(P_CY, 0.0));
        }

        aprilTag = procBuilder.build();

        VisionPortal.Builder portalBuilder = new VisionPortal.Builder()
                .setCamera(hw.get(WebcamName.class, CAMERA_NAME))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag);
        visionPortal = portalBuilder.build();

        exposureStage = 0;
        exposureStatus = "waiting for camera";
        clock.reset();
    }

    /** Restricts cluster targets to these shortNames. Pass nothing (or null) to accept all. */
    public void setAllowedClusters(String... shortNames) {
        if (shortNames == null) {
            allowedClusters = new String[0];
        } else {
            allowedClusters = shortNames.clone();
        }
    }

    /** Call once per loop. */
    public void update() {
        newFrame = false;
        applyManualExposureIfReady();
        if (aprilTag == null) return;

        List<AprilTagDetection> detections = aprilTag.getDetections();

        // The SDK returns the last frame's list again until the camera delivers a new one. Skip the
        // whole selection (including hysteresis timing) for a repeated frame, so it is only evaluated
        // once per camera frame and staleness keeps accruing if the camera freezes.
        if (!detections.isEmpty() && detections.get(0).frameAcquisitionNanoTime == lastFrameNanos) {
            return;
        }

        List<Candidate> clusterCandidates = new ArrayList<>();
        List<Candidate> singleCandidates = new ArrayList<>();
        StringBuilder seen = new StringBuilder();

        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) d;
                if (cluster.metadata == null || cluster.metadata.shortName == null) continue;
                String name = cluster.metadata.shortName;
                if (seen.length() > 0) seen.append(", ");
                seen.append(name);
                if (cluster.ftcPose == null) continue;
                if (!isAllowed(name)) continue;
                clusterCandidates.add(toCandidate(name, d));
            } else if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) d;
                if (single.metadata == null || single.ftcPose == null) continue;
                singleCandidates.add(toCandidate(single.metadata.name, d));
            }
        }
        clusterNamesSeen = seen.toString();

        if (!clusterCandidates.isEmpty()) {
            Candidate chosen = pickUpBasket(clusterCandidates);
            acceptTarget(chosen);
        } else if (!singleCandidates.isEmpty()) {
            // Fallback when no cluster is visible: highest single tag. No hysteresis here.
            upName = null;
            challengerName = null;
            Candidate best = singleCandidates.get(0);
            for (Candidate c : singleCandidates) {
                if (c.heightIn > best.heightIn) best = c;
            }
            acceptTarget(best);
        } else {
            // Nothing usable this frame. Keep the last target; hasFreshTarget() goes false after stale_ms.
            challengerName = null;
        }
    }

    /** True if a target was seen within stale_ms. */
    public boolean hasFreshTarget() {
        return haveTarget && getAgeMs() <= param(P_STALE_MS, 200.0);
    }

    /** Horizontal bearing to the target in degrees. Positive = left (FTC convention). */
    public double getBearingDeg() {
        return bearingDeg;
    }

    /** Horizontal distance to the target in inches, pitch corrected: hypot(x, forward). */
    public double getHorizDistIn() {
        return horizDistIn;
    }

    /** Target height in inches above the floor, pitch corrected: up + cam_height_in. */
    public double getHeightIn() {
        return heightIn;
    }

    public String getTargetName() {
        return targetName;
    }

    /** Milliseconds since the last valid target. Infinity if none has been seen. */
    public double getAgeMs() {
        if (lastSeenMs < 0) return Double.POSITIVE_INFINITY;
        return clock.milliseconds() - lastSeenMs;
    }

    /** Camera frame rate from the VisionPortal. */
    public double getFps() {
        if (visionPortal == null) return 0;
        return visionPortal.getFps();
    }

    /** Comma-joined cluster shortNames seen in the last update(), for telemetry. */
    public String getClusterNamesSeen() {
        return clusterNamesSeen;
    }

    /** Closes the VisionPortal to free the camera. */
    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
    }

    /** Status string of the manual exposure step, for telemetry. */
    public String getExposureStatus() {
        return exposureStatus;
    }

    // ---------------------------------------------------------------------------------------------

    private boolean isAllowed(String name) {
        if (allowedClusters == null || allowedClusters.length == 0) return true;
        for (String allowed : allowedClusters) {
            if (allowed != null && allowed.equals(name)) return true;
        }
        return false;
    }

    private Candidate toCandidate(String name, AprilTagDetection d) {
        Candidate c = new Candidate();
        c.name = name;
        c.frameNanos = d.frameAcquisitionNanoTime;
        c.bearingDeg = d.ftcPose.bearing;
        // Pitch-correct the camera-frame pose (x right, y forward, z up) by the camera tilt up.
        double theta = Math.toRadians(param(P_CAM_PITCH_UP, 0.0));
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);
        double y = d.ftcPose.y;
        double z = d.ftcPose.z;
        double forward = y * cos - z * sin;
        double up = y * sin + z * cos;
        c.horizDistIn = Math.hypot(d.ftcPose.x, forward);
        c.heightIn = up + param(P_CAM_HEIGHT, 10.0);
        return c;
    }

    /**
     * Picks the up basket. Switches to a new basket only when it is higher than the current one
     * by up_hysteresis_in, continuously for up_hysteresis_ms.
     */
    private Candidate pickUpBasket(List<Candidate> candidates) {
        Candidate best = candidates.get(0);
        for (Candidate c : candidates) {
            if (c.heightIn > best.heightIn) best = c;
        }

        Candidate current = null;
        if (upName != null) {
            for (Candidate c : candidates) {
                if (c.name.equals(upName)) {
                    current = c;
                    break;
                }
            }
        }

        if (current == null) {
            // Current up basket not visible (or none yet): take the best immediately.
            upName = best.name;
            challengerName = null;
            return best;
        }

        double hystIn = param(P_UP_HYST_IN, 3.0);
        double hystMs = param(P_UP_HYST_MS, 150.0);
        double nowMs = clock.milliseconds();

        boolean challengerHigher = !best.name.equals(current.name)
                && best.heightIn > current.heightIn + hystIn;

        if (challengerHigher) {
            if (!best.name.equals(challengerName)) {
                challengerName = best.name;
                challengerSinceMs = nowMs;
            }
            if (nowMs - challengerSinceMs >= hystMs) {
                upName = best.name;
                challengerName = null;
                return best;
            }
        } else {
            challengerName = null;
        }
        return current;
    }

    /**
     * Stores the chosen target only when it came from a new camera frame. A repeated frame changes
     * nothing, so lastSeenMs keeps aging and hasFreshTarget() goes false if the camera freezes.
     */
    private void acceptTarget(Candidate c) {
        if (c.frameNanos == lastFrameNanos) return;
        lastFrameNanos = c.frameNanos;
        newFrame = true;

        targetName = c.name;
        bearingDeg = c.bearingDeg;
        horizDistIn = c.horizDistIn;
        heightIn = c.heightIn;
        haveTarget = true;
        lastSeenMs = clock.milliseconds();
    }

    /** True only on the update() call where a new camera frame produced the target. */
    public boolean isNewFrame() {
        return newFrame;
    }

    /**
     * Applies manual exposure and gain once the camera is streaming. Non-blocking: each call does
     * at most one step, with a short wait between setting Manual mode and setting values.
     */
    private void applyManualExposureIfReady() {
        if (visionPortal == null || exposureStage >= 2) return;
        try {
            if (exposureStage == 0) {
                if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
                ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
                if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                    exposureControl.setMode(ExposureControl.Mode.Manual);
                }
                exposureTimer.reset();
                exposureStage = 1;
                exposureStatus = "mode set";
                return;
            }

            // Stage 1: wait ~50 ms after mode change (matches the SDK sample's sleep).
            if (exposureTimer.milliseconds() < 50) return;

            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            long minExp = exposureControl.getMinExposure(TimeUnit.MILLISECONDS) + 1;
            long maxExp = exposureControl.getMaxExposure(TimeUnit.MILLISECONDS);
            long wantExp = Math.round(param(P_EXPOSURE_MS, 5.0));
            exposureControl.setExposure(Math.max(minExp, Math.min(maxExp, wantExp)), TimeUnit.MILLISECONDS);

            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            int minGain = gainControl.getMinGain();
            int maxGain = gainControl.getMaxGain();
            int wantGain = (int) Math.round(param(P_GAIN, 200.0));
            gainControl.setGain(Math.max(minGain, Math.min(maxGain, wantGain)));

            exposureStage = 2;
            exposureStatus = "applied";
        } catch (Exception e) {
            // Camera does not support manual controls, or it failed. Stop retrying.
            exposureStage = 2;
            exposureStatus = "failed: " + e.getMessage();
        }
    }

    /** Reads a web param, or returns the fallback if the param is missing. */
    private double param(String key, double fallback) {
        if (web == null) return fallback;
        Double v = web.getParameter(key);
        return v == null ? fallback : v;
    }
}
