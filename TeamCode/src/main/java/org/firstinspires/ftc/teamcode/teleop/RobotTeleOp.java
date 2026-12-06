
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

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
    private static final double FAR_PRESET_RPM = 3400.0;
    private static final double MID_PRESET_RPM = 2750.0;

    // Drivetrain configuration
    private static final double NORMAL_DRIVE_SPEED = 1.0;
    private static final double PARK_DRIVE_SPEED = 0.30;

    // Flower servo position limits
<<<<<<< Updated upstream
    private static final double FLOWER_MIN_POSITION = 0.0240;
    private static final double FLOWER_MAX_POSITION = 0.1100;
=======
    private static final double FLOWER_MIN_POSITION = 0.0140;
    private static final double FLOWER_MAX_POSITION = 0.1050;
>>>>>>> Stashed changes

    // Flower servo movement speed
    private static final double FLOWER_STEP_POSITION = 0.0100;
    private static final long FLOWER_STEP_INTERVAL_MS = 35;

    // Park Mode
    private boolean parkMode = false;
    private boolean previousParkButton = false;

    private double joystickToRPM(double joystickValue, double maxRPM) {
        double magnitude = Math.abs(joystickValue);

        if (magnitude < JOYSTICK_DEADZONE) {
            return 0.0;
        }

        return MIN_SHOOTER_RPM
                + (maxRPM - MIN_SHOOTER_RPM) * magnitude;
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
                () -> -gamepad1.left_stick_y
                        * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED),

                () -> gamepad1.left_stick_x
                        * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED),

                () -> gamepad1.right_stick_x
                        * (parkMode ? PARK_DRIVE_SPEED : NORMAL_DRIVE_SPEED)
        );

        // Initialize left shooter
        DcMotorEx leftShooter = hardwareMap.get(
                DcMotorEx.class, "left_shooter"
        );

        leftShooter.setDirection(DcMotor.Direction.REVERSE);
        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Initialize flower positional servo
        Servo flowerServo = hardwareMap.get(
                Servo.class, "flower_servo"
        );

        // Start at minimum position
        double flowerPosition = FLOWER_MIN_POSITION;
        flowerServo.setPosition(flowerPosition);

        long lastFlowerMovement = 0;

        // Initialize first intake
        DcMotor intakeFirst = hardwareMap.get(
                DcMotor.class, "intake_first"
        );

        intakeFirst.setDirection(DcMotor.Direction.FORWARD);

        // Initialize second intake
        DcMotor intakeSecond = hardwareMap.get(
                DcMotor.class, "intake_second"
        );

        intakeSecond.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addLine("Robot Initialized");
        telemetry.addLine("Flower Servo: Controller 1 Trigger Control");
        telemetry.addLine("Left Trigger: Up");
        telemetry.addLine("Right Trigger: Down");
        telemetry.addData("Flower Minimum Position", FLOWER_MIN_POSITION);
        telemetry.addData("Flower Maximum Position", FLOWER_MAX_POSITION);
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

            // Flower servo incremental trigger control
            long currentTime = System.currentTimeMillis();

            if (currentTime - lastFlowerMovement >= FLOWER_STEP_INTERVAL_MS) {

                if (gamepad1.left_trigger > 0.1
                        && gamepad1.right_trigger <= 0.1) {

                    // Left trigger moves flower upward
                    flowerPosition += FLOWER_STEP_POSITION;

                } else if (gamepad1.right_trigger > 0.1
                        && gamepad1.left_trigger <= 0.1) {

                    // Right trigger moves flower downward
                    flowerPosition -= FLOWER_STEP_POSITION;
                }

                // Limit servo position to measured minimum and maximum
                flowerPosition = Math.max(
                        FLOWER_MIN_POSITION,
                        Math.min(FLOWER_MAX_POSITION, flowerPosition)
                );

                flowerServo.setPosition(flowerPosition);

                lastFlowerMovement = currentTime;
            }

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

            telemetry.addData(
                    "Flower Servo Position",
                    "%.4f",
                    flowerPosition
            );

            telemetry.addData(
                    "Flower Servo Status",
                    flowerPosition <= FLOWER_MIN_POSITION ? "LOWERED"
                            : flowerPosition >= FLOWER_MAX_POSITION ? "RAISED"
                            : "MOVING"
            );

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

            idle();
        }

        // Stop all motors
        drive.stop();

        leftShooter.setPower(0.0);

        intakeFirst.setPower(0.0);
        intakeSecond.setPower(0.0);
    }
}
