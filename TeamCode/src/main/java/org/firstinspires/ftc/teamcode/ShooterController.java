package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Owns the twin-flywheel shooter (shooterL REVERSE, shooterR FORWARD).
 * - Registers and reads its tuning parameters from WebInterface.
 * - Pushes PIDF to the motors only when a value changed.
 * - Maps (horizontal distance, height) to a target RPM by table interpolation.
 * - Commands velocity (ticks/s = rpm * 28 / 60) and reports whether both wheels are at speed.
 */
public class ShooterController {

    private static final double TICKS_PER_REV = 28.0;
    private static final int TABLE_SIZE = 5;

    private static final double DEFAULT_IDLE_RPM = 1850;
    private static final double DEFAULT_READY_TOL_RPM = 50;
    private static final double[] DEFAULT_RPM_D = {24, 48, 72, 96, 120};
    private static final double[] DEFAULT_RPM_V = {1600, 1850, 2100, 2350, 2600};

    private final DcMotorEx left;
    private final DcMotorEx right;
    private final WebInterface web;

    private final double defaultP;
    private final double defaultI;
    private final double defaultD;
    private final double defaultF;

    private double targetRpm = 0.0;

    // Last PIDF values sent to the motors. NaN forces the first updatePidfIfChanged() to send.
    private double lastP = Double.NaN;
    private double lastI = Double.NaN;
    private double lastD = Double.NaN;
    private double lastF = Double.NaN;

    public ShooterController(DcMotorEx left, DcMotorEx right, WebInterface web) {
        this.left = left;
        this.right = right;
        this.web = web;

        right.setDirection(DcMotor.Direction.FORWARD);
        left.setDirection(DcMotor.Direction.REVERSE);
        right.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        left.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        web.addParameter("shooter_speed", DEFAULT_IDLE_RPM, 5000);

        // PIDF defaults come from the motor, with P overridden as the team has always done.
        PIDFCoefficients defaults = left.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        defaults.p = 90;
        defaultP = defaults.p;
        defaultI = defaults.i;
        defaultD = defaults.d;
        defaultF = defaults.f;

        web.addParameter("Kp_shooter", defaultP);
        web.addParameter("Ki_shooter", defaultI);
        web.addParameter("Kd_shooter", defaultD);
        web.addParameter("Kf_shooter", defaultF);

        for (int k = 0; k < TABLE_SIZE; k++) {
            web.addParameter("rpm_d" + (k + 1), DEFAULT_RPM_D[k], 200);
            web.addParameter("rpm_v" + (k + 1), DEFAULT_RPM_V[k], 5000);
        }

        // Negative range needs the 4-arg overload: the 3-arg form forces min to 0.
        web.addParameter("k_height", 0, 50, -50);
        web.addParameter("ready_rpm_tol", DEFAULT_READY_TOL_RPM, 500);
    }

    /** Call every loop. Sends PIDF to both motors only if a value changed since the last send. */
    public void updatePidfIfChanged() {
        double p = param("Kp_shooter", defaultP);
        double i = param("Ki_shooter", defaultI);
        double d = param("Kd_shooter", defaultD);
        double f = param("Kf_shooter", defaultF);

        if (p == lastP && i == lastI && d == lastD && f == lastF) return;

        PIDFCoefficients c = new PIDFCoefficients(p, i, d, f);
        left.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
        right.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);

        lastP = p;
        lastI = i;
        lastD = d;
        lastF = f;
    }

    /**
     * Target RPM for a shot at the given horizontal distance and height (inches).
     * Linear interpolation over the rpm_d/rpm_v table, clamped at the ends,
     * plus k_height * heightIn. Result is never negative.
     */
    public double rpmFor(double horizDistIn, double heightIn) {
        double[] d = new double[TABLE_SIZE];
        double[] v = new double[TABLE_SIZE];
        for (int k = 0; k < TABLE_SIZE; k++) {
            d[k] = param("rpm_d" + (k + 1), DEFAULT_RPM_D[k]);
            v[k] = param("rpm_v" + (k + 1), DEFAULT_RPM_V[k]);
        }

        // Sort by distance (insertion sort, table is tiny) so a mis-ordered table still interpolates.
        for (int a = 1; a < TABLE_SIZE; a++) {
            for (int b = a; b > 0 && d[b - 1] > d[b]; b--) {
                double td = d[b - 1]; d[b - 1] = d[b]; d[b] = td;
                double tv = v[b - 1]; v[b - 1] = v[b]; v[b] = tv;
            }
        }

        double base;
        if (horizDistIn <= d[0]) {
            base = v[0];
        } else if (horizDistIn >= d[TABLE_SIZE - 1]) {
            base = v[TABLE_SIZE - 1];
        } else {
            base = v[TABLE_SIZE - 1];
            for (int k = 0; k < TABLE_SIZE - 1; k++) {
                if (horizDistIn <= d[k + 1]) {
                    double span = d[k + 1] - d[k];
                    double t = span > 0 ? (horizDistIn - d[k]) / span : 0.0;
                    base = v[k] + t * (v[k + 1] - v[k]);
                    break;
                }
            }
        }

        double rpm = base + param("k_height", 0) * heightIn;
        return Math.max(0.0, rpm);
    }

    /** Sets the wheel target and commands both motors immediately. Negative values are treated as 0. */
    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0.0, rpm);
        double ticksPerSec = targetRpm * TICKS_PER_REV / 60.0;
        left.setVelocity(ticksPerSec);
        right.setVelocity(ticksPerSec);
    }

    /** On: target = shooter_speed parameter (idle). Off: target = 0. */
    public void setIdle(boolean on) {
        setTargetRpm(on ? param("shooter_speed", DEFAULT_IDLE_RPM) : 0.0);
    }

    public void stop() {
        setTargetRpm(0.0);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getLeftRpm() {
        return left.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getRightRpm() {
        return right.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    /** True when a target is set and both wheels are within ready_rpm_tol of it. */
    public boolean isAtSpeed() {
        if (targetRpm <= 0.0) return false;
        double tol = param("ready_rpm_tol", DEFAULT_READY_TOL_RPM);
        return Math.abs(getLeftRpm() - targetRpm) <= tol
                && Math.abs(getRightRpm() - targetRpm) <= tol;
    }

    /** Reads a web parameter, falling back if it is missing (getParameter returns null for unknown keys). */
    private double param(String key, double fallback) {
        Double value = web.getParameter(key);
        return value != null ? value : fallback;
    }
}
