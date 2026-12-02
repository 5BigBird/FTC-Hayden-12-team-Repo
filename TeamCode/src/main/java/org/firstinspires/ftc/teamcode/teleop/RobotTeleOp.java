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
    static final double TICKS_PER_REV = 28.0; // Encoder measures motor shaft before 3:1 gearbox
    static final double MAX_SHOOTER_RPM = 6000;
    static final double MIN_SHOOTER_RPM = 2000;
    static final double JOYSTICK_DEADZONE = 0.05;

    // Convert joystick input into a shooter RPM target
    public double joystickToRPM(double joystickValue) {

        if (Math.abs(joystickValue) < JOYSTICK_DEADZONE) {
            return 0;
        }

        double magnitude = Math.abs(joystickValue);

        return MIN_SHOOTER_RPM +
                (MAX_SHOOTER_RPM - MIN_SHOOTER_RPM) * magnitude;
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

        // Initialize intake motors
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

            // -------------------------
            // CONTROLLER 1: DRIVETRAIN
            // -------------------------

            driveCommand.execute();

            // -------------------------
            // CONTROLLER 2: SHOOTERS
            // -------------------------

            // Right shooter RPM control
            double rightTargetRPM =
                    joystickToRPM(-gamepad2.right_stick_y);

            double rightTargetVelocity =
                    rightTargetRPM * TICKS_PER_REV / 60.0;

            rightShooter.setVelocity(rightTargetVelocity);

            // Left shooter RPM control (not wired yet)
            /*
            double leftTargetRPM =
                    joystickToRPM(-gamepad2.left_stick_y);

            double leftTargetVelocity =
                    leftTargetRPM * TICKS_PER_REV / 60.0;

            leftShooter.setVelocity(leftTargetVelocity);
            */

            // -------------------------
            // INTAKE CONTROLS
            // -------------------------

            // First intake: right bumper forward, right trigger reverse
            if (gamepad2.right_bumper) {
                intakeFirst.setPower(1.0);
            } else if (gamepad2.right_trigger > 0.1) {
                intakeFirst.setPower(-gamepad2.right_trigger);
            } else {
                intakeFirst.setPower(0);
            }

            // Second intake: left bumper forward, left trigger reverse
            if (gamepad2.left_bumper) {
                intakeSecond.setPower(1.0);
            } else if (gamepad2.left_trigger > 0.1) {
                intakeSecond.setPower(-gamepad2.left_trigger);
            } else {
                intakeSecond.setPower(0);
            }

            // -------------------------
            // FLOWER SERVO (NOT WIRED)
            // -------------------------

            /*
            // Y button moves flower mechanism up
            if (gamepad2.y) {
                flowerServo.setPosition(1.0);
            }

            // A button moves flower mechanism down
            else if (gamepad2.a) {
                flowerServo.setPosition(0.0);
            }
            */

            // -------------------------
            // TELEMETRY
            // -------------------------

            double rightActualRPM =
                    (rightShooter.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Right Target RPM", "%.0f", rightTargetRPM);
            telemetry.addData("Right Actual RPM", "%.0f", rightActualRPM);

            telemetry.update();
        }

        // -------------------------
        // STOP MOTORS
        // -------------------------

        drive.stop();

        rightShooter.setPower(0);

        intakeFirst.setPower(0);
        intakeSecond.setPower(0);

        // Left shooter stop (not wired yet)
        /*
        leftShooter.setPower(0);
        */
    }
}