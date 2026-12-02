
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
// import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class RobotTeleOp extends LinearOpMode {

    // Shooter constants
    static final double TICKS_PER_REV = 28.0;
    static final double MAX_SHOOTER_RPM = 6000;
    static final double MIN_SHOOTER_RPM = 2000;
    static final double JOYSTICK_DEADZONE = 0.05;

    // Drive sensitivity
    static final double NORMAL_DRIVE_SPEED = 1.0;
    static final double PARK_DRIVE_SPEED = 0.30;

    // Park Mode toggle
    boolean parkMode = false;
    boolean bButtonReady = true;

    public double joystickToRPM(double joystickValue) {

        if (Math.abs(joystickValue) < JOYSTICK_DEADZONE) {
            return 0;
        }

        double magnitude = Math.abs(joystickValue);

        return MIN_SHOOTER_RPM
                + (MAX_SHOOTER_RPM - MIN_SHOOTER_RPM) * magnitude;
    }

    @Override
    public void runOpMode() {

        // Initialize drivetrain
        DriveSubsystem drive = new DriveSubsystem();
        drive.init(hardwareMap);

        DriveCommand driveCommand = new DriveCommand(
                drive,
                () -> -gamepad1.left_stick_y
                        * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED),

                () -> gamepad1.left_stick_x
                        * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED),

                () -> gamepad1.right_stick_x
                        * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED)
        );

        // Initialize right shooter
        DcMotorEx rightShooter =
                hardwareMap.get(DcMotorEx.class, "right_shooter");

        rightShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Left shooter (not wired yet)
        /*
        DcMotorEx leftShooter =
                hardwareMap.get(DcMotorEx.class, "left_shooter");

        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        */

        // Initialize intakes
        DcMotor intakeFirst =
                hardwareMap.get(DcMotor.class, "intake_first");

        intakeFirst.setDirection(DcMotor.Direction.REVERSE);

        DcMotor intakeSecond =
                hardwareMap.get(DcMotor.class, "intake_second");

        // Flower servo (not wired yet)
        /*
        Servo flowerServo =
                hardwareMap.get(Servo.class, "flower_servo");
        */

        telemetry.addLine("Robot Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Park Mode toggle
            if (gamepad1.b && bButtonReady) {
                parkMode = !parkMode;
                bButtonReady = false;
            }

            if (!gamepad1.b) {
                bButtonReady = true;
            }

            // Drivetrain
            driveCommand.execute();

            // Right shooter
            double rightTargetRPM =
                    joystickToRPM(-gamepad2.right_stick_y);

            double rightTargetVelocity =
                    rightTargetRPM * TICKS_PER_REV / 60.0;

            rightShooter.setVelocity(rightTargetVelocity);

            // Left shooter (not wired yet)
            /*
            double leftTargetRPM =
                    joystickToRPM(-gamepad2.left_stick_y);

            double leftTargetVelocity =
                    leftTargetRPM * TICKS_PER_REV / 60.0;

            leftShooter.setVelocity(leftTargetVelocity);
            */

            // First intake
            if (gamepad2.right_bumper) {
                intakeFirst.setPower(1.0);
            } else if (gamepad2.right_trigger > 0.1) {
                intakeFirst.setPower(-gamepad2.right_trigger);
            } else {
                intakeFirst.setPower(0);
            }

            // Second intake
            if (gamepad2.left_bumper) {
                intakeSecond.setPower(1.0);
            } else if (gamepad2.left_trigger > 0.1) {
                intakeSecond.setPower(-gamepad2.left_trigger);
            } else {
                intakeSecond.setPower(0);
            }

            // Flower servo (not wired yet)
            /*
            if (gamepad2.y) {
                flowerServo.setPosition(1.0);
            } else if (gamepad2.a) {
                flowerServo.setPosition(0.0);
            }
            */

            // Telemetry
            double rightActualRPM =
                    (rightShooter.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Park Mode",
                    parkMode ? "ON (30%)" : "OFF (100%)");

            telemetry.addData("Right Target RPM",
                    "%.0f", rightTargetRPM);

            telemetry.addData("Right Actual RPM",
                    "%.0f", rightActualRPM);

            telemetry.update();
        }

        // Stop motors
        drive.stop();

        rightShooter.setPower(0);

        intakeFirst.setPower(0);
        intakeSecond.setPower(0);

        // Left shooter (not wired yet)
        /*
        leftShooter.setPower(0);
        */
    }
}
