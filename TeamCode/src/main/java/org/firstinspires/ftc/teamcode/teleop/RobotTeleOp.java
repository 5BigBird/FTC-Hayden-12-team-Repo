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

    // Shooter configuration
    private static final double TICKS_PER_REV = 28.0;

    private static final double LEFT_MAX_SHOOTER_RPM = 2500.0;
    private static final double MIN_SHOOTER_RPM = 2000.0;

    private static final double JOYSTICK_DEADZONE = 0.05;

    // Shooter presets
    private static final double FAR_PRESET_RPM = 3750.0;
    private static final double MID_PRESET_RPM = 3250.0;

    // Drivetrain configuration
    private static final double NORMAL_DRIVE_SPEED = 1.0;
    private static final double PARK_DRIVE_SPEED = 0.30;

    private boolean parkMode = false;
    private boolean previousParkButton = false;

    /*
    // Flower servo position tracking
    private double flowerPosition = 0.0;
    private static final double SERVO_SPEED = 0.02;
    */

    private double joystickToRPM(double joystickValue, double maxRPM) {
        double magnitude = Math.abs(joystickValue);

        if (magnitude < JOYSTICK_DEADZONE) {
            return 0.0;
        }

        return MIN_SHOOTER_RPM + (maxRPM - MIN_SHOOTER_RPM) * magnitude;
    }

    private double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    private double getActualRPM(DcMotorEx motor) {
        return motor.getVelocity() / TICKS_PER_REV * 60.0;
    }

    @Override
    public void runOpMode() {

        // Initialize drivetrain
        DriveSubsystem drive = new DriveSubsystem();
        drive.init(hardwareMap);

        DriveCommand driveCommand = new DriveCommand(
                drive,
                () -> -gamepad1.left_stick_y * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED),
                () -> gamepad1.left_stick_x * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED),
                () -> gamepad1.right_stick_x * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED)
        );

        // Initialize left shooter
        DcMotorEx leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        leftShooter.setDirection(DcMotor.Direction.REVERSE);
        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        /*
        // Initialize flower positional servo
        Servo flowerServo = hardwareMap.get(Servo.class, "flower_servo");
        */

        // Initialize first intake
        DcMotor intakeFirst = hardwareMap.get(DcMotor.class, "intake_first");
        intakeFirst.setDirection(DcMotor.Direction.FORWARD);

        // Initialize second intake
        DcMotor intakeSecond = hardwareMap.get(DcMotor.class, "intake_second");
        intakeSecond.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addLine("Robot Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Park Mode toggle
            boolean parkPressed = gamepad1.b;

            if (parkPressed && !previousParkButton) {
                parkMode = !parkMode;
            }

            previousParkButton = parkPressed;

            // Drivetrain
            driveCommand.execute();

            /*
            // Flower mechanism incremental control
            if (gamepad1.dpad_up) {
                flowerPosition += SERVO_SPEED;
            } else if (gamepad1.dpad_down) {
                flowerPosition -= SERVO_SPEED;
            }

            flowerPosition = Math.max(0.0, Math.min(1.0, flowerPosition));
            flowerServo.setPosition(flowerPosition);
            */

            // Shooter target RPM
            double leftTargetRPM = 0.0;

            // Shooter presets
            if (gamepad1.x) {
                leftTargetRPM = FAR_PRESET_RPM;
            } else if (gamepad2.dpad_down) {
                leftTargetRPM = MID_PRESET_RPM;
            }

            // Manual left shooter control overrides presets
            if (Math.abs(gamepad2.left_stick_y) >= JOYSTICK_DEADZONE) {
                leftTargetRPM = joystickToRPM(
                        -gamepad2.left_stick_y,
                        LEFT_MAX_SHOOTER_RPM
                );
            }

            // Apply shooter velocity
            if (leftTargetRPM > 0.0) {
                leftShooter.setVelocity(
                        rpmToTicksPerSecond(leftTargetRPM)
                );
            } else {
                leftShooter.setPower(0.0);
            }

            // First intake
            if (gamepad2.right_bumper) {
                intakeFirst.setPower(1.0);
            } else if (gamepad2.right_trigger > 0.1) {
                intakeFirst.setPower(-gamepad2.right_trigger);
            } else {
                intakeFirst.setPower(0.0);
            }

            // Second intake
            if (gamepad2.left_bumper) {
                intakeSecond.setPower(1.0);
            } else if (gamepad2.left_trigger > 0.1) {
                intakeSecond.setPower(-gamepad2.left_trigger);
            } else {
                intakeSecond.setPower(0.0);
            }

            // Telemetry
            telemetry.addData(
                    "Park Mode",
                    parkMode ? "ON (30%)" : "OFF (100%)"
            );

            /*
            telemetry.addData(
                    "Flower Servo Position",
                    "%.2f",
                    flowerPosition
            );
            */

            telemetry.addData(
                    "Left Target RPM",
                    "%.0f",
                    leftTargetRPM
            );

            telemetry.addData(
                    "Left Actual RPM",
                    "%.0f",
                    getActualRPM(leftShooter)
            );

            telemetry.addData(
                    "First Intake",
                    gamepad2.right_bumper ? "Forward"
                            : gamepad2.right_trigger > 0.1 ? "Reverse" : "Off"
            );

            telemetry.addData(
                    "Second Intake",
                    gamepad2.left_bumper ? "Forward"
                            : gamepad2.left_trigger > 0.1 ? "Reverse" : "Off"
            );

            telemetry.update();
        }

        // Stop all motors
        drive.stop();
        leftShooter.setPower(0.0);
        intakeFirst.setPower(0.0);
        intakeSecond.setPower(0.0);
    }
}