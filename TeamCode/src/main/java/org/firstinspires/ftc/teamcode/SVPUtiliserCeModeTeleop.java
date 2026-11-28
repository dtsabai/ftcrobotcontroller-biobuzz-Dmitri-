/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.Rev9AxisImu;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.hardware.IMU;

import com.qualcomm.robotcore.hardware.Servo;


import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

//import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.Camera;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.matrices.VectorF;



import java.util.ArrayList;
import java.util.Arrays;

import java.io.IOException;
import java.util.Locale;


/*
 * This OpMode illustrates how to program your robot to drive field relative.  This means
 * that the robot drives the direction you push the joystick regardless of the current orientation
 * of the robot.
 *
 * This OpMode assumes that you have four mecanum wheels each on its own motor named:
 *   front_left_motor, front_right_motor, back_left_motor, back_right_motor
 *
 *   and that the left motors are flipped such that when they turn clockwise the wheel moves backwards
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 *
 */
@TeleOp(name = "Robot: Field Relative Mecanum Drive MAIN YAY", group = "Robot")
public class SVPUtiliserCeModeTeleop extends LinearOpMode {
    // This declares the four motors needed
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;

    DcMotor shooterL;


    DcMotor intake;

    DcMotor feeder;

    DcMotor shooterR;

//    Rev9AxisImu imu;

    IMU imu;

//    Orientation angles;

    SparkFunOTOS.Pose2D otos0Pos;

    WebTelemetryStreamer webTelemetryStreamer;

    WebInterface webInterface;

    boolean shooterToggle = false;
    boolean lastGamepadX = false;

    Toggler aToggler = new Toggler();
    Toggler yToggler = new Toggler();


    DriveController driveController;

    double yawZero;

    SparkFunOTOS myOtos;

    // This declares the IMU needed to get the current direction the robot is facing
//    IMU imu;

    PIDController otosXController;
    PIDController otosYController;

    PIDController otosRotationController;
    PIDController apriltagRotationController;

    MotorSpeedTracker shooterL_spt;
    MotorSpeedTracker shooterR_spt;

    Vision vision;
    TurretAim turret;
    ShooterController shooter;
    ElapsedTime loopTimer = new ElapsedTime();

    boolean doingOtosTest = false;

    Servo turret0;

    @Override
    public void runOpMode() {
//        Rev9AxisImu.Parameters parameters = new Rev9AxisImu.Parameters(new Rev9AxisImuOrientationOnRobot(Rev9AxisImuOrientationOnRobot.LogoFacingDirection.UP, Rev9AxisImuOrientationOnRobot.I2cPortFacingDirection.BACKWARD));
//        imu = hardwareMap.get(Rev9AxisImu.class, "external_imu");

        Rev9AxisImu.Parameters parameters = new Rev9AxisImu.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu = hardwareMap.get(IMU.class, "imu"); // internal IMU
        imu.initialize(parameters);

        System.out.println("MAIN ACTUAL OPCODE YAY A");

        myOtos = hardwareMap.get(SparkFunOTOS.class, "otos0");
        System.out.println("calibrating otos IMU");
        myOtos.calibrateImu();
        myOtos.resetTracking();

        myOtos.setLinearUnit(DistanceUnit.INCH);
        myOtos.setAngularUnit(AngleUnit.DEGREES);

        myOtos.setOffset(new SparkFunOTOS.Pose2D(-6, 0, 90));


        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");

        shooterL = hardwareMap.get(DcMotor.class, "shooterL");
        shooterR = hardwareMap.get(DcMotor.class, "shooterR");
        intake = hardwareMap.get(DcMotor.class, "intake");
        feeder = hardwareMap.get(DcMotor.class, "feeder");

        turret0 = hardwareMap.get(Servo.class, "turret0");

        for (LynxModule m : hardwareMap.getAll(LynxModule.class)) {
            m.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        shooterL_spt = new MotorSpeedTracker(shooterL, 28);
        shooterR_spt = new MotorSpeedTracker(shooterR, 28);

        webTelemetryStreamer = new WebTelemetryStreamer(8886);
        webTelemetryStreamer.setChannels(new ArrayList<String>(Arrays.asList("shooterR_speed", "shooterR_current", "shooterL_speed", "shooterL_current", "intake_speed", "intake_current", "feeder_speed", "feeder_current", "SPshooter_speed", "SPfeeder_speed", "SPintake_speed", "battery_voltage", "otos0_x", "otos0_y", "otos0_h", "shooterL_speed_eec", "shooterR_speed_eec", "speed_backleft", "speed_backright", "speed_frontleft", "speed_frontright", "tag_range", "tag_bearing", "tag_height", "aim_error", "turret_angle", "shooter_target_rpm", "shooter_ready", "vision_fps")));
        Thread webTelemetryStreamerThread = new Thread(webTelemetryStreamer);
        webTelemetryStreamerThread.start(); // start server

        webInterface = new WebInterface(8885);
        // webInterface.addParameter("shooter_power", 0.6);
        // webInterface.addParameter("feeder_power", 0.6); //0.4

        webInterface.addParameter("feeder_speed", 2500, 4000);
        webInterface.addParameter("intake_speed", 2500, 5000);
        webInterface.addParameter("basket_half_width_in", 6, 24);

        webInterface.addParameter("Kp_drive", 0.01);
        webInterface.addParameter("Ki_drive", 0.00);
        webInterface.addParameter("Kd_drive", 0.00);



        // shooter_speed and Kp/Ki/Kd/Kf_shooter are registered by ShooterController


        // do not adjust these
        otosXController = new PIDController(0.0, 0.0, 0.0);
        otosYController = new PIDController(0.0, 0.0, 0.0);
        otosRotationController = new PIDController(0.0, 0.0, 0.0);


        apriltagRotationController = new PIDController(0.0, 0.0, 0.0);

        // ---

        // adjust these
        webInterface.addParameter("Kp_otos", 0.08, 1);
        webInterface.addParameter("Ki_otos", 0.00003, 1);
        webInterface.addParameter("Kd_otos", 0.125, 1);

        webInterface.addParameter("Kp_otosh", 0.01, 1);
        webInterface.addParameter("Ki_otosh", 0.00001, 1);
        webInterface.addParameter("Kd_otosh", 0.009, 1);

//        webInterface.addParameter("Kp_otos", 0.01, 1);
//        webInterface.addParameter("Ki_otos", 0.0, 1);
//        webInterface.addParameter("Kd_otos", 0.0, 1);
//
//        webInterface.addParameter("Kp_otosh", 0.001, 1);
//        webInterface.addParameter("Ki_otosh", 0.0, 1);
//        webInterface.addParameter("Kd_otosh", 0.0, 1);


        webInterface.addParameter("Kp_aprilh", 0.0007, 1);
        webInterface.addParameter("Ki_aprilh", 0.000002, 1);
        webInterface.addParameter("Kd_aprilh", 0.004, 1);

        //
        webInterface.addParameter("turretAngleRange", 0.49, 1);
//        webInterface.addParameter("turretAngleRange", 200, 2000, 0);


//        webInterface.addParameter("dbsizec", 0.3);
//        webInterface.addParameter("dbdepthc", 0.3);

        // Vision, TurretAim and ShooterController register web parameters, so build them before the server thread starts.
        vision = new Vision();
        vision.init(hardwareMap, webInterface);
        turret = new TurretAim(turret0, webInterface);
        shooter = new ShooterController((DcMotorEx) shooterL, (DcMotorEx) shooterR, webInterface);

        Thread webInterfaceThread = new Thread(webInterface);
        webInterfaceThread.start(); // start server

//        SoundPlayer soundPlayer = new SoundPlayer(1, 4096);
//        soundPlayer.play()
//        SoundPlayer.getInstance().startPlaying();



        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

//        feeder.setDirection(DcMotor.Direction.REVERSE);
        feeder.setDirection(DcMotor.Direction.FORWARD);
        feeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // shooterL / shooterR direction and mode are set by ShooterController

        /*
        // We set the left motors in reverse which is needed for drive trains where the left
        // motors are opposite to the right ones.
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);

        // This uses RUN_USING_ENCODER to be more accurate.   If you don't have the encoder
        // wires, you should remove these
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        */



//        imu = hardwareMap.get(IMU.class, "imu");
        // This needs to be changed to match the orientation on your robot
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

//        RevHubOrientationOnRobot orientationOnRobot = new
//                RevHubOrientationOnRobot(logoDirection, usbDirection);
//        imu.initialize(new IMU.Parameters(orientationOnRobot));


        driveController = new DriveController(imu, frontRightDrive, frontLeftDrive, backLeftDrive, backRightDrive, new PIDController(0.02, 0.001, 0.001));//new PIDController(0.0, 0.0, 0.0));
        driveController.init();

        // init loop: keep updating vision before Play so the camera's manual exposure gets applied
        while (!isStarted() && !isStopRequested()) {
            vision.update();
            telemetry.addData("Vision", vision.hasFreshTarget() ? vision.getTargetName() : "no target");
            telemetry.addData("Clusters seen", vision.getClusterNamesSeen());
            telemetry.update();
        }

//        angles = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);



        otos0Pos = myOtos.getPosition();

        // imu is reset so this is 0
//        driveController.yawZero = 0.0 - angles.firstAngle;
//        yawZero = 0.0 - angles.firstAngle;

        // i hate this
        aToggler.currentState = true;

        turret.center();
        loopTimer.reset();

        int loopcounter = 0;
        while (opModeIsActive()) {
            loop2(loopcounter++);
        }

        vision.close();
        shooter.stop();

        webInterface.stop();

        try {
            webTelemetryStreamer.stop();
        } catch (IOException e) {}
    }

    private double avg(double a, double b) {
        return (a + b)/2;
    }

    private double boolToDoubleBecauseItWontCast(boolean input) {
        return input ? 1.0 : 0.0;
    }

    private String f0(double v) {
        return String.format(Locale.US, "%.0f", v);
    }

    private String f1(double v) {
        return String.format(Locale.US, "%.1f", v);
    }

    public void loop2(int loopcounter) {
        telemetry.addLine("A (hold): auto aim + auto fire    RT (hold): manual feed    B: reverse feeder/intake");
        telemetry.addLine("Back: shooter idle toggle    LB: intake    Dpad L/R or gamepad2 right stick X: turret");
        telemetry.addLine("Dpad up: reset yaw    Dpad down: reset OTOS");
        telemetry.addLine("Hold left bumper to drive in robot relative");
        telemetry.addLine("The left joystick sets the robot direction");
        telemetry.addLine("Moving the right joystick left and right turns the robot");

//        boolean doingOtosTest = gamepad1.back;


        // dpad down to reset otos
        if (gamepad1.dpad_down) {
            myOtos.resetTracking();
        }

        otos0Pos = myOtos.getPosition();

        shooterL_spt.update();
        shooterR_spt.update();


        driveController.setMeasuredYaw(otos0Pos.h);


//        doingOtosTest = doingOtosTest ^ gamepad1.backWasPressed();

//        if (gamepad1.leftBumperWasPressed()) {
//            doingOtosTest = true;
//        }
//        if (gamepad1.leftBumperWasReleased()) {
//            doingOtosTest = false;
//        }

        driveController.drivingPID.setCoefs(
                webInterface.getParameter("Kp_drive"),
                webInterface.getParameter("Ki_drive"),
                webInterface.getParameter("Kd_drive")
        );

//        driveController.drivingPID.deadbandSizeCoef = webInterface.getParameter("dbsizec");
//        driveController.drivingPID.deadbandDepthCoef = webInterface.getParameter("dbdepthc");

//        driveController.drivingPID.setDeadbandStuff(webInterface.getParameter("dbsizec"), webInterface.getParameter("dbdepthc"));

        shooter.updatePidfIfChanged();

//        System.out.print("hashfuaehwoigfheraoiwghioe: ");
//        System.out.println(webInterface.getParameter("Kp_drive"));
//        System.out.println(driveController.drivingPID.Kp);
//        System.out.println(driveController.drivingPID.Ki);
//        System.out.println(driveController.drivingPID.Kd);


//        angles = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);

        telemetry.addData("connection", imu.getConnectionInfo());

        // wrong labels
//        telemetry.addData("heading", formatAngle(angles.angleUnit, angles.firstAngle));
//        telemetry.addData("roll", formatAngle(angles.angleUnit, angles.secondAngle));
//        telemetry.addData("pitch", formatAngle(angles.angleUnit, angles.thirdAngle));



//        SparkFunOTOS.Pose2D otosPos = myOtos.getPosition();


//        for (AprilTagDetection detection : currentDetections) {
//            if (detection.metadata != null) {
//                telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
//                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
//                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
//                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
//            }
//        }


        // ---- vision, turret and shooter ----
        double dt = loopTimer.seconds();
        loopTimer.reset();

        vision.update();
        aToggler.update(gamepad1.back);

        // manual turret: gamepad2 right stick X, or gamepad1 dpad left / right (not while auto fire A is held)
        if (!gamepad1.a) {
            if (Math.abs(gamepad2.right_stick_x) > 0.05) {
                turret.manualNudge(gamepad2.right_stick_x, dt);
            }
            if (gamepad1.dpad_left) {
                turret.manualNudge(+1, dt);
            }
            if (gamepad1.dpad_right) {
                turret.manualNudge(-1, dt);
            }
        }

        // auto fire: hold A
        boolean autoFire = gamepad1.a;
        boolean fresh = vision.hasFreshTarget();
        double basketHalfWidthIn = webInterface.getParameter("basket_half_width_in");
        double basketHalfAngleDeg = Math.toDegrees(Math.atan(basketHalfWidthIn / Math.max(vision.getHorizDistIn(), 1)));
        boolean aimed = fresh && Math.abs(vision.getBearingDeg()) < basketHalfAngleDeg;
        boolean ready = false;

        if (autoFire) {
            if (vision.hasFreshTarget()) {
                if (vision.isNewFrame()) {
                    turret.aim(vision.getBearingDeg());
                }
                shooter.setTargetRpm(shooter.rpmFor(vision.getHorizDistIn(), vision.getHeightIn()));
            } else {
                turret.hold();
                shooter.setIdle(true);
            }
            ready = aimed && shooter.isAtSpeed() && turret.isSettled() && !turret.isAtLimit();
        } else {
            shooter.setIdle(aToggler.currentState);
        }

        // driver station telemetry
        telemetry.addData("target", vision.getTargetName());
        telemetry.addData("dist (in)", f1(vision.getHorizDistIn()));
        telemetry.addData("height (in)", f1(vision.getHeightIn()));
        telemetry.addData("bearing (deg)", f1(vision.getBearingDeg()));
        telemetry.addData("age (ms)", f0(vision.getAgeMs()));
        telemetry.addData("fps", f1(vision.getFps()));
        telemetry.addData("clusters seen", vision.getClusterNamesSeen());
        telemetry.addData("shooter target rpm", f0(shooter.getTargetRpm()));
        telemetry.addData("shooter left rpm", f0(shooter.getLeftRpm()));
        telemetry.addData("shooter right rpm", f0(shooter.getRightRpm()));
        telemetry.addData("turret deg", f1(turret.getAngleDeg()));
        telemetry.addData("flags", "fresh=" + fresh + " aimed=" + aimed
                + " atSpeed=" + shooter.isAtSpeed() + " settled=" + turret.isSettled());
        telemetry.addData("status", !autoFire ? "auto fire off (hold A)"
                : (ready ? "READY" : (turret.isAtLimit() ? "TURN ROBOT - turret at limit" : "not ready")));



//        if (gamepad1.right_bumper) {
//            telemetry.addLine("apriltag");
//
//            AprilTagSingleDetection detection = currentDetections.stream()
//                    .filter(d -> d instanceof AprilTagSingleDetection)
//                    .map(d -> (AprilTagSingleDetection) d)
//                    .filter(d -> d.id == 30) // id 32
//                    .findFirst()
//                    .orElse(null);
//
//            if (detection != null) {
//                    apriltagRotationController.setTarget(300); // 300 pixels
//
//                    double rotationSignal = apriltagRotationController.loop(detection.center.y);
//                    double npos = turret0.getPosition() + rotationSignal;
//
//                    double mx = webInterface.getParameter("turretAngleRange") * 0.5;
//                    if (npos > mx) {
//                        npos = mx;
//                    }
//                    if (npos < -mx) {
//                        npos = -mx;
//                    }
//
//                    turret0.setPosition(npos);
//            }
//        } else {


//        for (AprilTagDetection detection : currentDetections) {
//            if (detection.metadata != null && detection.ftcPose != null) {
//                telemetry.addLine(String.format("\n==== (ID %d) %s", detection.id, detection.metadata.name));
//                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
//                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
//                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
//            } else {
//                telemetry.addLine(String.format("\n==== (ID %d) Unknown", detection.id));
//                telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detection.center.x, detection.center.y));
//            }
//        }

        // send slower to stop network getting backed up (maybe it would help if I don't flush data inside of sendData - oh wait I'm already doing that)
        if (true) {
//        if (loopcounter % 2 == 0) {
//            if (currentDetections.size() > 0) {
//                AprilTagDetection detection = currentDetections.get(0);
//                webTelemetryStreamer.sendData("xa", detection.ftcPose.x);
//                webTelemetryStreamer.sendData("ya", detection.ftcPose.y);
//                webTelemetryStreamer.sendData("za", detection.ftcPose.z);
//            }

            double horrible_coefficient = 20;

            webTelemetryStreamer.sendData("shooterL_current", ((DcMotorEx) shooterL).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("shooterL_speed", horrible_coefficient * ((DcMotorEx) shooterL).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("shooterR_current", ((DcMotorEx) shooterR).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("shooterR_speed", horrible_coefficient * ((DcMotorEx) shooterR).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("feeder_current", ((DcMotorEx) feeder).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("feeder_speed", horrible_coefficient * ((DcMotorEx) feeder).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("intake_current", ((DcMotorEx) intake).getCurrent(CurrentUnit.MILLIAMPS) / 1000);
            webTelemetryStreamer.sendData("intake_speed", horrible_coefficient * ((DcMotorEx) intake).getVelocity(AngleUnit.DEGREES) / 6.0);

            webTelemetryStreamer.sendData("SPintake_speed", webInterface.getParameter("intake_speed"));
            webTelemetryStreamer.sendData("SPshooter_speed", webInterface.getParameter("shooter_speed"));
            webTelemetryStreamer.sendData("SPfeeder_speed", webInterface.getParameter("feeder_speed"));

            // from elapsed encoder count (motorspeedtracker)
            webTelemetryStreamer.sendData("shooterL_speed_eec", shooterL_spt.rpm());
            webTelemetryStreamer.sendData("shooterR_speed_eec", shooterR_spt.rpm());

            webTelemetryStreamer.sendData("speed_backleft", horrible_coefficient * ((DcMotorEx) backLeftDrive).getVelocity(AngleUnit.DEGREES) / 6.0);
            webTelemetryStreamer.sendData("speed_backright", horrible_coefficient * ((DcMotorEx) backRightDrive).getVelocity(AngleUnit.DEGREES) / 6.0);
            webTelemetryStreamer.sendData("speed_frontleft", horrible_coefficient * ((DcMotorEx) frontLeftDrive).getVelocity(AngleUnit.DEGREES) / 6.0);
            webTelemetryStreamer.sendData("speed_frontright", horrible_coefficient * ((DcMotorEx) frontRightDrive).getVelocity(AngleUnit.DEGREES) / 6.0);





            //            webTelemetryStreamer.sendData("voltage", voltageSensor.getVoltage());

//            webTelemetryStreamer.sendData("backspin_current", shooterR.getCurrent(CurrentUnit.MILLIAMPS) / 1000);
//            webTelemetryStreamer.sendData("backspin_speed", horrible_coefficient * intake.getVelocity(AngleUnit.DEGREES) / 6.0);

//            webTelemetryStreamer.sendData("rpm_i", rpm);
//            webTelemetryStreamer.sendData("ratio_i", ratio);
//            webTelemetryStreamer.sendData("rpm_back_i", rpm * ratio);

            // vision / turret / shooter
            webTelemetryStreamer.sendData("tag_range", vision.getHorizDistIn());
            webTelemetryStreamer.sendData("tag_bearing", vision.getBearingDeg());
            webTelemetryStreamer.sendData("tag_height", vision.getHeightIn());
            webTelemetryStreamer.sendData("aim_error", vision.getBearingDeg());
            webTelemetryStreamer.sendData("turret_angle", turret.getAngleDeg());
            webTelemetryStreamer.sendData("shooter_target_rpm", shooter.getTargetRpm());
            webTelemetryStreamer.sendData("shooter_ready", ready ? 1 : 0);
            webTelemetryStreamer.sendData("vision_fps", vision.getFps());

            webTelemetryStreamer.sendUpdateFrame();


//            webTelemetryStreamer.sendData("heading", angles.firstAngle);
//            webTelemetryStreamer.sendData("roll", angles.secondAngle);
//            webTelemetryStreamer.sendData("pitch", angles.thirdAngle);
//
//            webTelemetryStreamer.sendData("PIDTarget", (180/3.14159) * driveController.drivingPID.target);
//            webTelemetryStreamer.sendData("PIDOutput", driveController.drivingPID.output);
//
//            webTelemetryStreamer.sendData("x", gamepad1.left_stick_x * 100.0);
//            webTelemetryStreamer.sendData("y", gamepad1.left_stick_y * 100.0);
//            webTelemetryStreamer.sendData("theta", gamepad1.right_stick_x * 100.0);
//
//            webTelemetryStreamer.sendData("current_frontLeftDrive", ((DcMotorEx) frontLeftDrive).getCurrent(CurrentUnit.MILLIAMPS));
//            webTelemetryStreamer.sendData("current_frontRightDrive", ((DcMotorEx) frontRightDrive).getCurrent(CurrentUnit.MILLIAMPS));
//            webTelemetryStreamer.sendData("current_backLeftDrive", ((DcMotorEx) backLeftDrive).getCurrent(CurrentUnit.MILLIAMPS));
//            webTelemetryStreamer.sendData("current_backRightDrive", ((DcMotorEx) backRightDrive).getCurrent(CurrentUnit.MILLIAMPS));

//            webTelemetryStreamer.sendData("speed_shooter", -((DcMotorEx) shooterL).getVelocity(AngleUnit.DEGREES));
//
//            webTelemetryStreamer.sendData("speed_intake", -((DcMotorEx) intake).getVelocity(AngleUnit.DEGREES));
//            webTelemetryStreamer.sendData("speed_feeder", -((DcMotorEx) feeder).getVelocity(AngleUnit.DEGREES));
//            webTelemetryStreamer.sendData("speed_feeder2", ((DcMotorEx) shooterR).getVelocity(AngleUnit.DEGREES));
//
//
//            webTelemetryStreamer.sendData("current_shooter", ((DcMotorEx) shooterL).getCurrent(CurrentUnit.MILLIAMPS));
//            webTelemetryStreamer.sendData("current_intake", ((DcMotorEx) intake).getCurrent(CurrentUnit.MILLIAMPS));
//            webTelemetryStreamer.sendData("current_feeder", ((DcMotorEx) feeder).getCurrent(CurrentUnit.MILLIAMPS));
//            webTelemetryStreamer.sendData("current_feeder2", ((DcMotorEx) shooterR).getCurrent(CurrentUnit.MILLIAMPS));


            webTelemetryStreamer.sendData("otos0_x", otos0Pos.x);
            webTelemetryStreamer.sendData("otos0_y", otos0Pos.y);
            webTelemetryStreamer.sendData("otos0_h", otos0Pos.h);

            // get voltage sensor (there are two one is on the expansion hub and this is not ideal as it does not specify which one to use)
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                webTelemetryStreamer.sendData("battery_voltage", sensor.getVoltage());
                break;
            }
        }

        // TODO: make opmode just to test every motors' current draw individually under no load

        double invert_all_emergency = ((Math.min((gamepad1.left_bumper ? 1 : 0) + (gamepad2.left_bumper ? 1 : 0), 1.0)) * 2 - 1);

        // If you press the A button, then you reset the Yaw to be zero from the way
        // the robot is currently pointing
//        if (gamepad1.y) {
//            imu.resetYaw();
//        }

        // disabled: drives robot autonomously to OTOS origin - unsafe in matches
        /*
        if (gamepad1.x) {
            telemetry.addLine("otosTest");

            // todo: use settable target
            otosXController.setTarget(0);
            otosYController.setTarget(0);
            otosRotationController.setTarget(0);

            double xSignal = otosXController.loop(otos0Pos.x);
            double ySignal = otosYController.loop(otos0Pos.y);
            double rotationSignal = otosRotationController.loop(otos0Pos.h);

            driveController.driveFieldRelative(-ySignal, -xSignal, rotationSignal);
        }
        */
        driveController.driveFieldRelative(jsrc(gamepad1.left_stick_y), -jsrc(gamepad1.left_stick_x), -jsrc(gamepad1.right_stick_x));

        yToggler.update(gamepad1.y);


        // for testing turret
//        if (yToggler.currentState) {
//            frontLeftDrive.setTargetPosition((int) (webInterface.getParameter("turretAngleRange") * gamepad1.right_stick_y));
//            frontLeftDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//            telemetry.addLine("turret something");
//        }

        /*
        if (!doingOtosTest) {
            if (!gamepad1.right_bumper && false) {
                // working:
                driveController.driveFieldRelative(jsrc(gamepad1.left_stick_y), jsrc(gamepad1.left_stick_x), jsrc(gamepad1.right_stick_x));
                // should attempt to correct for unintentional rotation
                //            driveController.driveFieldRelativeAuto(jsrc(gamepad1.left_stick_y), jsrc(gamepad1.left_stick_x), jsrc(gamepad1.right_stick_x));
            } else {
//                telemetry.addLine("RIGHT BUMPER");
//                drive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

                // doingApriltagRotationTest
                telemetry.addLine("apriltag");

//                AprilTagDetection detection = currentDetections.stream()
//                        .filter(d -> d.id == 32) // id 32
//                        .findFirst()
//                        .orElse(null);

//                if (detection != null) {
//                    apriltagRotationController.setTarget(300); // 300 pixels
//
//                    double rotationSignal = apriltagRotationController.loop(detection.center.x);

//                    driveController.driveFieldRelative(jsrc(gamepad1.left_stick_y), jsrc(gamepad1.left_stick_x), rotationSignal + jsrc(gamepad1.right_stick_x));
//                } else {
                    driveController.driveFieldRelative(jsrc(gamepad1.left_stick_y), jsrc(gamepad1.left_stick_x), jsrc(gamepad1.right_stick_x));
//                }
            }
        }*/

//        if (gamepad1.x && !lastGamepadX) {
//            shooterToggle = !shooterToggle;
//        }

        if (gamepad1.dpad_up) {
            driveController.yawZero = otos0Pos.h;
        }

//        lastGamepadX = gamepad1.x;


//        aToggler.update(gamepad1.a);
//        bToggler.update(gamepad1.left_bumper);





        // double shooterPowerCoef = webInterface.getParameter("shooter_power"); // 0.80;
        // double upperWheelPower = webInterface.getParameter("feeder_power");  // 0.3
        double restPowerLevel = 1.9; // 1.9


        double reversalSignal = 1 - (2 * boolToDoubleBecauseItWontCast(gamepad1.b));

        ((DcMotorEx) intake).setVelocity(reversalSignal * boolToDoubleBecauseItWontCast(gamepad1.left_bumper) * webInterface.getParameter("intake_speed"));

        // feeder: auto fire feeds only when ready, otherwise RT feeds manually.
        // B reversal does not apply to the feeder while A is held.
        double feederGate = autoFire ? (ready ? 1.0 : 0.0) : boolToDoubleBecauseItWontCast(gamepad1.right_trigger > 0.5);
        double feederDirection = autoFire ? 1.0 : reversalSignal;
        ((DcMotorEx) feeder).setVelocity(-feederDirection * feederGate * webInterface.getParameter("feeder_speed"));

        
        otosXController.setCoefs(
                webInterface.getParameter("Kp_otos"),
                webInterface.getParameter("Ki_otos"),
                webInterface.getParameter("Kd_otos")
        );

        otosYController.setCoefs(
                webInterface.getParameter("Kp_otos"),
                webInterface.getParameter("Ki_otos"),
                webInterface.getParameter("Kd_otos")
        );

        otosRotationController.setCoefs(
                webInterface.getParameter("Kp_otosh"),
                webInterface.getParameter("Ki_otosh"),
                webInterface.getParameter("Kd_otosh")
        );

        apriltagRotationController.setCoefs(
                webInterface.getParameter("Kp_aprilh"),
                webInterface.getParameter("Ki_aprilh"),
                webInterface.getParameter("Kd_aprilh")
        );

        // OTOS position PID test:
//        if (doingOtosTest) {
//            telemetry.addLine("otosTest");
//
//            otosXController.setTarget(2);
//            otosYController.setTarget(3);
//            otosRotationController.setTarget(0);
//
//            double xSignal = otosXController.loop(otosPos.x);
//            double ySignal = otosYController.loop(otosPos.y);
//            double rotationSignal = -otosRotationController.loop(otosPos.h);
//
//            webTelemetryStreamer.sendData("xSignal", xSignal);
//            webTelemetryStreamer.sendData("ySignal", ySignal);
//            webTelemetryStreamer.sendData("rotationSignal", rotationSignal);
//
//            driveController.driveFieldRelative(xSignal, ySignal, rotationSignal);
//        }


        // telemetry.addData("shooter_power", webInterface.getParameter("shooter_power"));

//        gamepad2.resetEdgeDetection();
        gamepad1.resetEdgeDetection(); // used to toggle otos test thing
        telemetry.update();
    }

    String formatAngle(AngleUnit angleUnit, double angle) {
        return formatDegrees(AngleUnit.DEGREES.fromUnit(angleUnit, angle));
    }

    String formatDegrees(double degrees){
        return String.format(Locale.getDefault(), "%.1f", AngleUnit.DEGREES.normalize(degrees));
    }

    private double jsrc(double power) {
//        double a = 3.7;
//        double b = 0.43;
//        double a = 3.33;
//        double b = 0.35;

        double a = 5.1;
        double b = 0.25;

        return (Math.signum(power)*Math.pow(Math.abs(power), a) + (power * b)) / (1 + b);
    }
}
