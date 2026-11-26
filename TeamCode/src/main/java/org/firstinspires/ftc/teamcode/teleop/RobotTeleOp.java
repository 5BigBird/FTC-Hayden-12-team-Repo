
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class RobotTeleOp extends LinearOpMode {

    // Shooter constants
    // Encoder measures the motor shaft before the 3:1 gearbox
    static final double TICKS_PER_REV = 28.0;

    static final double MAX_SHOOTER_RPM = 6000;
    static final double MIN_SHOOTER_RPM = 2000;

    static final double JOYSTICK_DEADZONE = 0.05;

    // Convert joystick position into target RPM
    private double joystickToRPM(double joystickValue) {

        // Stop shooter when joystick is centered
        if (Math.abs(joystickValue) < JOYSTICK_DEADZONE) {
            return 0;
        }

        // Determine direction
        double direction = Math.signum(joystickValue);

        // Calculate RPM between minimum and maximum
        double magnitude = Math.abs(joystickValue);

        double rpm = MIN_SHOOTER_RPM +
                magnitude * (MAX_SHOOTER_RPM - MIN_SHOOTER_RPM);

        return direction * rpm;
    }

    @Override
    public void runOpMode() {

        // Initialize drivetrain
        DriveSubsystem drive = new DriveSubsystem();
        drive.init(hardwareMap);

        DriveCommand driveCommand = new DriveCommand(
                drive,
                () -> -gamepad1.left_stick_y,
                () -> gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x
        );

        // Initialize shooter motors
        DcMotorEx leftShooter =
                hardwareMap.get(DcMotorEx.class, "left_shooter");

        DcMotorEx rightShooter =
                hardwareMap.get(DcMotorEx.class, "right_shooter");

        // Initialize intake motors
        DcMotor intakeFirst =
                hardwareMap.get(DcMotor.class, "intake_first");

        DcMotor intakeSecond =
                hardwareMap.get(DcMotor.class, "intake_second");

        // Initialize flower motor
        DcMotor flowerMotor =
                hardwareMap.get(DcMotor.class, "flower_motor");

        // Initialize shooter encoders
        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        rightShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Wait for start
        waitForStart();

        while (opModeIsActive()) {

            // =====================================
            // CONTROLLER 1: DRIVETRAIN
            // =====================================

            driveCommand.execute();

            // =====================================
            // CONTROLLER 2: SHOOTERS
            // =====================================

            // Calculate target motor RPM
            double leftTargetRPM =
                    joystickToRPM(-gamepad2.left_stick_y);

            double rightTargetRPM =
                    joystickToRPM(-gamepad2.right_stick_y);

            // Convert RPM to encoder ticks per second
            double leftTargetVelocity =
                    leftTargetRPM * TICKS_PER_REV / 60.0;

            double rightTargetVelocity =
                    rightTargetRPM * TICKS_PER_REV / 60.0;

            // Set shooter motor velocities
            leftShooter.setVelocity(leftTargetVelocity);
            rightShooter.setVelocity(rightTargetVelocity);

            // =====================================
            // CONTROLLER 2: INTAKES
            // =====================================

            // Right bumper = first intake
            intakeFirst.setPower(
                    gamepad2.right_bumper ? 1.0 : 0.0
            );

            // Left bumper = second intake
            intakeSecond.setPower(
                    gamepad2.left_bumper ? 1.0 : 0.0
            );

            // =====================================
            // CONTROLLER 2: FLOWER MECHANISM
            // =====================================

            // Y = move up
            // A = move down
            if (gamepad2.y) {
                flowerMotor.setPower(0.5);
            } else if (gamepad2.a) {
                flowerMotor.setPower(-0.5);
            } else {
                flowerMotor.setPower(0.0);
            }

            // =====================================
            // SHOOTER RPM TELEMETRY
            // =====================================

            // Read actual motor RPM
            double leftActualRPM =
                    (leftShooter.getVelocity() / TICKS_PER_REV) * 60.0;

            double rightActualRPM =
                    (rightShooter.getVelocity() / TICKS_PER_REV) * 60.0;

            // Display target and actual RPM
            telemetry.addData("Left Target RPM", "%.0f", leftTargetRPM);
            telemetry.addData("Left Actual RPM", "%.0f", leftActualRPM);

            telemetry.addData("Right Target RPM", "%.0f", rightTargetRPM);
            telemetry.addData("Right Actual RPM", "%.0f", rightActualRPM);

            telemetry.update();
        }

        // =====================================
        // STOP ALL MOTORS WHEN OPMODE ENDS
        // =====================================

        driveCommand.end();

        leftShooter.setPower(0);
        rightShooter.setPower(0);

        intakeFirst.setPower(0);
        intakeSecond.setPower(0);

        flowerMotor.setPower(0);
    }
}