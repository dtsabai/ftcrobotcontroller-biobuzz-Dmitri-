package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

/**
 * Turret aiming helper. Converts a bearing error (degrees) into servo position
 * steps, keeping the commanded position in a field instead of reading the servo back.
 *
 * Software angle: angleDeg = (position - 0.5) * turret_deg_per_unit.
 * Positive bearing is corrected by stepping in the direction given by turret_dir.
 */
public class TurretAim {

    private static final double SETTLE_STEP_DEG = 0.5;
    private static final int SETTLE_FRAMES = 2;

    private final Servo turret;
    private final WebInterface web;

    private double position = 0.5;      // commanded servo position, always within [0, 1]
    private double filteredBearing = 0; // low-pass filtered bearing (deg)
    private boolean filterPrimed = false;
    private int settledFrames = 0;      // consecutive aim() calls with a small step

    public TurretAim(Servo turret, WebInterface web) {
        this.turret = turret;
        this.web = web;

        web.addParameter("turret_deg_per_unit", 360, 1000);
        web.addParameter("turret_limit_deg", 90, 180);
        web.addParameter("aim_kp", 0.6, 2);
        web.addParameter("aim_max_step_deg", 8, 45);
        web.addParameter("aim_filter", 0.5, 1);
        web.addParameter("turret_dir", 1, 1, -1); // min must be -1, WebInterface defaults min to 0
        web.addParameter("turret_manual_dps", 120, 360);

        turret.setPosition(position);
    }

    public void center() {
        position = 0.5;
        turret.setPosition(position);
        resetFilter();
    }

    /**
     * Steps the turret toward the target. Call once per frame with a fresh bearing.
     */
    public void aim(double bearingDeg) {
        double alpha = clamp(param("aim_filter"), 0, 1);
        if (!filterPrimed) {
            filteredBearing = bearingDeg;
            filterPrimed = true;
        } else {
            filteredBearing = alpha * filteredBearing + (1 - alpha) * bearingDeg;
        }

        double kp = param("aim_kp");
        double maxStep = Math.abs(param("aim_max_step_deg"));
        double dir = param("turret_dir") >= 0 ? 1.0 : -1.0;

        double desiredStep = clamp(kp * filteredBearing, -maxStep, maxStep) * dir;
        double oldAngle = getAngleDeg();
        double limit = Math.abs(param("turret_limit_deg"));
        double targetAngle = clamp(oldAngle + desiredStep, -limit, limit);

        commit(targetAngle);

        double appliedStep = getAngleDeg() - oldAngle;
        if (Math.abs(appliedStep) < SETTLE_STEP_DEG) {
            settledFrames++;
        } else {
            settledFrames = 0;
        }
    }

    /**
     * Manual control. stickValue in [-1, 1] drives the turret at turret_manual_dps.
     */
    public void manualNudge(double stickValue, double dtSec) {
        double stick = clamp(stickValue, -1, 1);
        if (stick == 0) return;

        double dir = param("turret_dir") >= 0 ? 1.0 : -1.0;
        double limit = Math.abs(param("turret_limit_deg"));
        double targetAngle = clamp(getAngleDeg() + dir * stick * param("turret_manual_dps") * dtSec, -limit, limit);
        commit(targetAngle);

        settledFrames = 0;
        resetFilter();
    }

    /**
     * Keeps the current position and drops the filter state. Turret is not settled afterwards.
     */
    public void hold() {
        turret.setPosition(position);
        resetFilter();
        settledFrames = 0;
    }

    public boolean isSettled() {
        return settledFrames >= SETTLE_FRAMES;
    }

    public boolean isAtLimit() {
        return Math.abs(getAngleDeg()) >= Math.abs(param("turret_limit_deg")) - 1;
    }

    public double getAngleDeg() {
        return (position - 0.5) * param("turret_deg_per_unit");
    }

    // Sets the servo to the given software angle, clamped to the servo range.
    private void commit(double angleDeg) {
        double degPerUnit = param("turret_deg_per_unit");
        if (degPerUnit <= 1e-6) {
            // Unusable scale (slider at 0): hold position rather than dividing by zero.
            turret.setPosition(position);
            return;
        }
        position = clamp(0.5 + angleDeg / degPerUnit, 0, 1);
        turret.setPosition(position);
    }

    private void resetFilter() {
        filterPrimed = false;
        filteredBearing = 0;
    }

    private double param(String key) {
        Double v = web.getParameter(key);
        return v == null ? 0 : v;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
