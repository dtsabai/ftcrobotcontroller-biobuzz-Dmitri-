package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev9AxisImu;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * BIOBUZZ autonomous: spin up, aim at the up basket and auto-fire for up to auto_fire_sec,
 * then drive off the line for auto_leave_sec.
 *
 * Shares the aim/ready logic with the TeleOp: the feeder only runs when the target is fresh,
 * the bearing is inside the basket opening, the shooter is at speed and the turret is settled.
 *
 * Tunable parameters are served on the WebInterface at port 8885.
 */
@Autonomous(name = "BIOBUZZ Auto Shoot", group = "Robot")
public class BiobuzzAuto extends LinearOpMode {

    private enum Phase { FIRE, LEAVE, DONE }

    private static final int WEB_PORT = 8885;

    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;
    private DcMotor intake;
    private DcMotorEx feeder;
    private DcMotorEx shooterL;
    private DcMotorEx shooterR;
    private Servo turret0;
    private IMU imu;

    private WebInterface webInterface;
    private Vision vision;
    private TurretAim turret;
    private ShooterController shooter;
    private DriveController driveController;

    private Phase phase = Phase.FIRE;
    private final ElapsedTime phaseTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // Bulk caching on every Lynx hub: one bulk read per loop instead of per-device reads.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // IMU: same setup as the TeleOp (internal "imu", hub orientation).
        Rev9AxisImu.Parameters imuParameters = new Rev9AxisImu.Parameters(
                new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(imuParameters);

        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");

        shooterL = hardwareMap.get(DcMotorEx.class, "shooterL");
        shooterR = hardwareMap.get(DcMotorEx.class, "shooterR");
        intake = hardwareMap.get(DcMotor.class, "intake");   // not used by this routine, held at 0
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        turret0 = hardwareMap.get(Servo.class, "turret0");

        feeder.setDirection(DcMotor.Direction.FORWARD);
        feeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setPower(0.0);

        // Web parameters. Every addParameter must happen before the server thread starts,
        // because WebInterface ignores registrations after that.
        webInterface = new WebInterface(WEB_PORT);

        vision = new Vision();
        vision.init(hardwareMap, webInterface);

        turret = new TurretAim(turret0, webInterface);
        shooter = new ShooterController(shooterL, shooterR, webInterface);

        webInterface.addParameter("auto_fire_sec", 10, 30);
        webInterface.addParameter("auto_leave_sec", 1.0, 5);
        webInterface.addParameter("auto_leave_power", 0.3, 1);
        webInterface.addParameter("feeder_speed", 2500, 4000);
        webInterface.addParameter("basket_half_width_in", 6, 24);

        Thread webInterfaceThread = new Thread(webInterface);
        webInterfaceThread.start();

        // Drive: DriveController.init() sets motor directions and modes.
        driveController = new DriveController(imu, frontRightDrive, frontLeftDrive, backLeftDrive,
                backRightDrive, new PIDController(0.02, 0.001, 0.001));
        driveController.init();

        // Everything from here on is covered by the finally cleanup, including STOP during init.
        // All objects used in finally are created above, before this point.
        try {
            // Keep the vision pipeline live during init so the driver can see what the camera sees.
            while (opModeInInit()) {
                vision.update();
                telemetry.addData("target", vision.getTargetName());
                telemetry.addData("target fresh", vision.hasFreshTarget());
                telemetry.addData("bearing deg", String.format(Locale.US, "%.1f", vision.getBearingDeg()));
                telemetry.addData("clusters seen", vision.getClusterNamesSeen());
                telemetry.addData("camera exposure", vision.getExposureStatus());
                telemetry.update();
                sleep(20);
            }

            waitForStart();

            turret.center();
            phase = Phase.FIRE;
            phaseTimer.reset();

            while (opModeIsActive()) {
                switch (phase) {
                    case FIRE:
                        if (phaseTimer.seconds() >= param("auto_fire_sec", 10)) {
                            shooter.stop();
                            feeder.setVelocity(0.0);
                            phase = Phase.LEAVE;
                            phaseTimer.reset();
                        } else {
                            runFire();
                        }
                        break;

                    case LEAVE:
                        if (phaseTimer.seconds() >= param("auto_leave_sec", 1.0)) {
                            driveController.drive(0.0, 0.0, 0.0);
                            phase = Phase.DONE;
                            phaseTimer.reset();
                        } else {
                            // DRIVE SIGN: needs verification on the robot. The TeleOp passes stick-forward
                            // (negative left_stick_y) straight into driveFieldRelative, so a NEGATIVE
                            // forward value is forward motion. If the robot drives backward, flip this sign.
                            driveController.drive(-param("auto_leave_power", 0.3), 0.0, 0.0);
                        }
                        break;

                    case DONE:
                    default:
                        // Idle; telemetry below.
                        break;
                }

                telemetry.addData("phase", phase);
                telemetry.addData("phase time s", String.format(Locale.US, "%.1f", phaseTimer.seconds()));
                telemetry.addData("target", vision.getTargetName());
                telemetry.addData("target fresh", vision.hasFreshTarget());
                telemetry.addData("bearing deg", String.format(Locale.US, "%.1f", vision.getBearingDeg()));
                telemetry.addData("turret deg", String.format(Locale.US, "%.1f", turret.getAngleDeg()));
                telemetry.addData("turret settled", turret.isSettled());
                telemetry.addData("shooter target rpm", String.format(Locale.US, "%.0f", shooter.getTargetRpm()));
                telemetry.addData("shooter L/R rpm", String.format(Locale.US, "%.0f / %.0f",
                        shooter.getLeftRpm(), shooter.getRightRpm()));
                telemetry.update();

                idle();
            }
        } finally {
            // Stop everything even if the OpMode is stopped mid-phase or during init.
            driveController.drive(0.0, 0.0, 0.0);
            feeder.setVelocity(0.0);
            vision.close();
            shooter.stop();
            webInterface.stop();
        }
    }

    /** One FIRE-phase loop: aim and spin up on a fresh target, otherwise hold and idle the shooter. */
    private void runFire() {
        vision.update();
        shooter.updatePidfIfChanged();

        boolean ready = false;
        if (vision.hasFreshTarget()) {
            double bearing = vision.getBearingDeg();
            double dist = vision.getHorizDistIn();

            // Only re-aim the turret when a fresh camera frame produced this target.
            if (vision.isNewFrame()) {
                turret.aim(bearing);
            }
            shooter.setTargetRpm(shooter.rpmFor(dist, vision.getHeightIn()));

            // Half-angle of the basket opening as seen from the shooter, in degrees.
            double halfWidth = param("basket_half_width_in", 6);
            double halfAngleDeg = dist > 1e-3 ? Math.toDegrees(Math.atan(halfWidth / dist)) : 90.0;

            ready = Math.abs(bearing) < halfAngleDeg
                    && shooter.isAtSpeed()
                    && turret.isSettled()
                    && !turret.isAtLimit();
        } else {
            turret.hold();
            shooter.setIdle(true);
        }

        feeder.setVelocity(ready ? -param("feeder_speed", 2500) : 0.0);
    }

    /** Null-safe read of a web parameter. */
    private double param(String key, double fallback) {
        Double value = webInterface == null ? null : webInterface.getParameter(key);
        return value != null ? value : fallback;
    }
}
