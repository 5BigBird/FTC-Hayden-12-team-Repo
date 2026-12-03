package org.firstinspires.ftc.teamcode.automode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.concurrent.TimeUnit;

@Autonomous(name="Luc full auto v1", group="Auto")

public class AutoControl_RED extends LinearOpMode {
    final double DESIRED_DISTANCE = 10.0; //  this is how close the camera should get to the target (inches)

    //  Set the GAIN constants to control the relationship between the measured position error, and how much power is
    //  applied to the drive motors to correct the error.
    //  Drive = Error * Gain    Make these values smaller for smoother control, or larger for a more aggressive response.
    final double SPEED_GAIN  =  0.02  ;   //  Forward Speed Control "Gain". e.g. Ramp up to 50% power at a 25 inch error.   (0.50 / 25.0)
    final double STRAFE_GAIN =  0.015 ;   //  Strafe Speed Control "Gain".  e.g. Ramp up to 37% power at a 25 degree Yaw error.   (0.375 / 25.0)
    final double TURN_GAIN   =  0.01  ;   //  Turn Control "Gain".  e.g. Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    final double MAX_AUTO_SPEED = 0.5;    //  Clip the approach speed to this max value (adjust for your robot)
    final double MAX_AUTO_STRAFE= 0.5;    //  Clip the strafing speed to this max value (adjust for your robot)
    final double MAX_AUTO_TURN  = 0.3;    //  Clip the turn speed to this max value (adjust for your robot)

    // cannon variables
    final double TARGET_SHOOTER_VELO = 1800.0; // Ticks per second (tune for your robot)
    final double VELO_TOLERANCE      = 75.0;   // Acceptable speed window
    final double FEED_POWER          = 0.8;    // Intake/feeder speed
    final long   SHOOT_DURATION_MS   = 2500;   // How long to feed pieces

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private static final boolean USE_WEBCAM = true;
    private final int DESIRED_TAG_ID = -1;    // The tag you want to approach, or set to -1 for ANY tag.
    private final String DESIRED_CLUSTER_NAME = "36h11"; // The cluster name you want to approach, or set null for ANY cluster.
    private boolean readyToShoot;
    private DcMotor intakeFirst;

    private DcMotor intakeSecond;
    private final double PI = 3.1415926535;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private boolean targetFound  = false;    // Set to true when an AprilTag/Cluster target is detected
    private String targetName    = "none";
    private int    targetID      = 0;
    private double targetRange   = 0;
    private double targetBearing = 0;
    private double targetYaw     = 0;
    @Override public void runOpMode() {
        double  drive           = 0;        // Desired forward power/speed (-1 to +1)
        double  angle          = 0;        // Desired angle to turn power/speed (-1 to +1)

        initAprilTag();

        telemetryAprilTag();
        // Display live camera performance diagnostics on Driver Station telemetry
        telemetry.addData("Status", "Streaming Live");
        telemetry.addData("Frames Per Second (FPS)", "%.1f", visionPortal.getFps());
        telemetry.addData("Camera Connection State", visionPortal.getCameraState());
        telemetry.update(); // Send telemetry packet to Driver Station

        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");


        // 1. Fix motor directions
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (USE_WEBCAM)
            setManualExposure(6, 250);  // Use low exposure time to reduce motion blur

        // intake settings
        intakeFirst = hardwareMap.get(DcMotor.class, "intake_first");
        intakeSecond = hardwareMap.get(DcMotor.class, "intake_second");

        // shooter settings
        DcMotorEx leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        DcMotorEx rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");

        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        rightShooter.setDirection(DcMotor.Direction.REVERSE); // Flip to leftShooter if needed

        // Pre-spin flywheels while aligning to AprilTag
        readyToShoot = false;

        // Wait for driver to press start
        telemetry.addData("Camera preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch START to start OpMode");
        telemetry.update();

// IMPORTANT: Make sure MoveRobot is initialized with your hardwareMap or motors!
// Example: MoveRobot.init(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            targetFound = false;

            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            for (AprilTagDetection detection : currentDetections) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection singleDetection = (AprilTagSingleDetection) detection;
                    if (singleDetection.metadata != null && ((DESIRED_TAG_ID < 0) || (singleDetection.id == DESIRED_TAG_ID))) {
                        targetName    = singleDetection.metadata.name;
                        targetID      = singleDetection.id;
                        targetRange   = singleDetection.ftcPose.range;
                        targetBearing = singleDetection.ftcPose.bearing;
                        targetYaw     = singleDetection.ftcPose.yaw;
                        targetFound   = true;
                        break;
                    }
                } else if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (DESIRED_CLUSTER_NAME == null || clusterDet.metadata.shortName.equals(DESIRED_CLUSTER_NAME)) {
                        targetName    = clusterDet.metadata.shortName;
                        targetID      = -1;
                        targetRange   = clusterDet.ftcPose.range;
                        targetBearing = clusterDet.ftcPose.bearing;
                        targetYaw     = clusterDet.ftcPose.yaw;
                        targetFound   = true;
                        break;
                    }
                }
            }

            // if the target is found
            if (targetFound) {
                double rangeError = targetRange - DESIRED_DISTANCE;
                double yawError   = targetYaw;     // Angle to square up with the tag
                double turnError  = targetBearing; // Angle to point the camera at the tag

                // Stop and shoot once within 1.5 inches and 2 degrees of the target
                if (Math.abs(rangeError) < 1.5 && Math.abs(turnError) < 2.0 && Math.abs(yawError) < 3.0) {
                    stopDriving();
                    readyToShoot = true;
                    break; // Exit alignment loop to shoot
                }

                // find the new error and then move towards it
                double forward = Range.clip(rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
                double strafe  = Range.clip(yawError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);
                double turn    = Range.clip(turnError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);

                driveMecanum(forward, strafe, turn);
            } else {
                // Slowly rotate to search if the tag isn't visible yet
                driveMecanum(0, 0, 0.2);
            }

            telemetry.addData("Left Velo", leftShooter.getVelocity());
            telemetry.addData("Right Velo", rightShooter.getVelocity());
            telemetry.update();
            sleep(10);
        }

        // --- SHOOTING SEQUENCE ---
        if (readyToShoot) {
            // 1. Start spinning the shooter flywheels ONLY
            leftShooter.setVelocity(TARGET_SHOOTER_VELO);
            rightShooter.setVelocity(TARGET_SHOOTER_VELO);

            // 2. Wait up to 2 seconds for flywheels to reach speed
            long spinupDeadline = System.currentTimeMillis() + 2000;
            while (opModeIsActive() && System.currentTimeMillis() < spinupDeadline) {
                telemetry.addData("Status", "Revving shooter...");
                telemetry.addData("Left Velo", leftShooter.getVelocity());
                telemetry.addData("Right Velo", rightShooter.getVelocity());
                telemetry.update();
                sleep(10);
            }

            // 3. Feed game pieces into the spinning wheels for SHOOT_DURATION_MS
            intakeFirst.setPower(-1);
            intakeSecond.setPower(1);
            long shootEnd = System.currentTimeMillis() + SHOOT_DURATION_MS;

            while (opModeIsActive() && System.currentTimeMillis() < shootEnd) {
                telemetry.addData("Status", "Firing!");
                telemetry.update();
                sleep(10);
            }
        }

        // Clean shutdown
        leftShooter.setPower(0);
        rightShooter.setPower(0);
        intakeFirst.setPower(0);
        intakeSecond.setPower(0);
        stopDriving();

// Ensure motors are completely stopped when OpMode finishes
        driveMecanum(0, 0, 0);

    }
    private void initAprilTag() {
        // Create the AprilTag processor by using a builder.
        aprilTag = new AprilTagProcessor.Builder().build();

        // Adjust Image Decimation to trade-off detection-range for detection-rate.
        // e.g. Some typical detection data using a Logitech C920 WebCam
        // Decimation = 1 ..  Detect 2" Tag from 10 feet away at 10 Frames per second
        // Decimation = 2 ..  Detect 2" Tag from 6  feet away at 22 Frames per second
        // Decimation = 3 ..  Detect 2" Tag from 4  feet away at 30 Frames Per Second
        // Decimation = 3 ..  Detect 5" Tag from 10 feet away at 30 Frames Per Second
        // Note: Decimation can be changed on-the-fly to adapt during a match.
        aprilTag.setDecimation(2);

        // Create the vision portal by using a builder.
        if (USE_WEBCAM) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(aprilTag)
                    .build();
        } else {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(BuiltinCameraDirection.BACK)
                    .addProcessor(aprilTag)
                    .build();
        }
    }
    private void telemetryAprilTag() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# of AprilTags Detected", currentDetections.size());
        telemetry.addData("April tags: ", currentDetections.toString());
        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;

                if (singleDet.metadata != null) {
                    telemetry.addLine(String.format("\n==== (ID %d) %s", singleDet.id, singleDet.metadata.name));
                    telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                    telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                    telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                } else {
                    telemetry.addLine(String.format("\n==== (ID %d) Unknown", singleDet.id));
                    telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", singleDet.center.x, singleDet.center.y));
                }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format("\n==== Tag Cluster (%s)", clusterDet.metadata.name));
                telemetry.addLine(String.format("Percent tags found: %d", clusterDet.percentClusterFound));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
            }
        }   // end for() loop

        // Add "key" information to telemetry
        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
        telemetry.addLine("RBE = Range, Bearing & Elevation");

    }   // end method telemetryAprilTag()

    private void    setManualExposure(int exposureMS, int gain) {
        // Wait for the camera to be open, then use the controls

        if (visionPortal == null) {
            return;
        }

        // Make sure camera is streaming before we try to set the exposure controls
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", "Waiting");
            telemetry.update();
            while (!isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                sleep(20);
            }
            telemetry.addData("Camera", "Ready");
            telemetry.update();
        }

        // Set camera controls unless we are stopping.
        if (!isStopRequested())
        {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                sleep(50);
            }
            exposureControl.setExposure((long)exposureMS, TimeUnit.MILLISECONDS);
            sleep(20);
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain(gain);
            sleep(20);
        }
    }


    public void driveForward(double power) { // go forwards
        frontLeft.setPower(power);
        frontRight.setPower(power);
        backLeft.setPower(power);
        backRight.setPower(power);
    }

    public void driveBackward(double power) { // go backwards
        frontLeft.setPower(-power);
        frontRight.setPower(-power);
        backLeft.setPower(-power);
        backRight.setPower(-power);
    }
    // RADIANS
    public void driveAngular(double power, double angle) { // angle will be 0 at forwards,
        // rotate left will be 90 degrees
        double velocity_x = power * Math.sin(angle);
        double velocity_y = power * Math.cos(angle);
        frontLeft.setPower(velocity_x + velocity_y);
        frontRight.setPower(-1 * (velocity_x - velocity_y));
        backLeft.setPower(velocity_x + velocity_y);
        backRight.setPower(-1 * (velocity_x - velocity_y));
    }
    public void stopDriving() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
    public void driveMecanum(double forward, double strafe, double turn) {
        double fl = forward + strafe - turn;
        double fr = forward - strafe + turn;
        double bl = forward - strafe - turn;
        double br = forward + strafe + turn;

        // Normalize wheel powers so none exceed 1.0
        double max = Math.max(Math.abs(fl), Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br))));
        if (max > 1.0) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }

        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

}



