package org.firstinspires.ftc.teamcode.automode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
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

@Autonomous(name="Waterloo auto", group="Auto")

public class AutoControlWaterloo extends LinearOpMode {

    //  Set the GAIN constants to control the relationship between the measured position error, and how much power is
    //  applied to the drive motors to correct the error.
    //  Drive = Error * Gain    Make these values smaller for smoother control, or larger for a more aggressive response.


    private static final double FLOWER_MIN_POSITION = 0.0170;
    private static final double FLOWER_MAX_POSITION = 0.0950;

    // Shooter variables
    private static final double TICKS_PER_REV = 28.0;
    private double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    // cannon variables
    final double TARGET_SHOOTER_VELO = 3250; // Ticks per second (tune for your robot)
    final long   SHOOT_DURATION_MS   = 2500;   // How long to feed pieces
    // wheels variables
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor intakeFirst;

    private DcMotor intakeSecond;
    @Override public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        Servo flowerServo = hardwareMap.get(
                Servo.class, "flower_servo"
        );
        flowerServo.setPosition(FLOWER_MAX_POSITION); // start pos

        // 1. Fix motor directions
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // intake settings
        intakeFirst = hardwareMap.get(DcMotor.class, "intake_first");
        intakeSecond = hardwareMap.get(DcMotor.class, "intake_second");

        intakeFirst.setDirection(DcMotor.Direction.REVERSE);
        intakeSecond.setDirection(DcMotor.Direction.REVERSE);


        // shooter settings
        DcMotorEx leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        DcMotorEx rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");

        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        rightShooter.setDirection(DcMotor.Direction.REVERSE); // Flip to leftShooter if needed

        // Pre-spin flywheels while aligning to AprilTag

        // Wait for driver to press start
        telemetry.addData("Camera preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch START to start OpMode");
        telemetry.update();

// IMPORTANT: Make sure MoveRobot is initialized with your hardwareMap or motors!
// Example: MoveRobot.init(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {


            // 1. Start spinning the shooter flywheels ONLY
            driveMecanum(0.3, 0 ,0 );
            sleep(500);
            driveMecanum(0, 0 ,0 );
            leftShooter.setVelocity(rpmToTicksPerSecond(TARGET_SHOOTER_VELO));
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
            telemetry.addData("intake powering", "intake powering");
            intakeFirst.setPower(1);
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



