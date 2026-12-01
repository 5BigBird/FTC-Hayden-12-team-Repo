
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class RobotTeleOp extends LinearOpMode {

    // =====================================
    // SHOOTER CONSTANTS
    // =====================================

    // Encoder measures the motor shaft before the 3:1 gearbox
    static final double TICKS_PER_REV = 28.0;

    static final double MAX_SHOOTER_RPM = 6000;
    static final double MIN_SHOOTER_RPM = 2000;

    static final double JOYSTICK_DEADZONE = 0.05;

    // =====================================
    // JOYSTICK TO RPM CONVERSION
    // =====================================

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

        // =====================================
        // INITIALIZE DRIVETRAIN
        // =====================================

        DriveSubsystem drive = new DriveSubsystem();
        drive.init(hardwareMap);

        DriveCommand driveCommand = new DriveCommand(
                drive,
                () -> -gamepad1.left_stick_y,
                () -> gamepad1.left_stick_x * -1,
                () -> gamepad1.right_stick_x
        );

        // =====================================
        // INITIALIZE SHOOTER MOTORS
        // =====================================

        // LEFT SHOOTER (NOT WIRED YET)

        /*
        DcMotorEx leftShooter =
                hardwareMap.get(DcMotorEx.class, "left_shooter");
        */

        // RIGHT SHOOTER (CONNECTED)

        DcMotorEx rightShooter =
                hardwareMap.get(DcMotorEx.class, "right_shooter");

        // =====================================
        // INITIALIZE INTAKE MOTORS
        // =====================================

        DcMotor intakeFirst =
                hardwareMap.get(DcMotor.class, "intake_first");

        intakeFirst.setDirection(DcMotor.Direction.REVERSE);

        DcMotor intakeSecond =
                hardwareMap.get(DcMotor.class, "intake_second");

        // =====================================
        // INITIALIZE FLOWER MOTOR
        // =====================================

        // FLOWER MECHANISM (NOT WIRED YET)

        /*
        DcMotor flowerMotor =
                hardwareMap.get(DcMotor.class, "flower_motor");
        */

        // =====================================
        // INITIALIZE SHOOTER ENCODERS
        // =====================================

        // LEFT SHOOTER (NOT WIRED YET)

        /*
        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        */

        // RIGHT SHOOTER (CONNECTED)

        rightShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // =====================================
        // WAIT FOR START
        // =====================================

        waitForStart();

        // =====================================
        // MAIN TELEOP LOOP
        // =====================================

        while (opModeIsActive()) {

            // =====================================
            // CONTROLLER 1: DRIVETRAIN
            // =====================================

            driveCommand.execute();

            // =====================================
            // CONTROLLER 2: SHOOTERS
            // =====================================

            // LEFT SHOOTER (NOT WIRED YET)

            /*
            double leftTargetRPM =
                    joystickToRPM(-gamepad2.left_stick_y);

            double leftTargetVelocity =
                    leftTargetRPM * TICKS_PER_REV / 60.0;

            leftShooter.setVelocity(leftTargetVelocity);
            */

            // RIGHT SHOOTER (CONNECTED)

            double rightTargetRPM =
                    joystickToRPM(-gamepad2.right_stick_y);

            // Convert RPM to encoder ticks per second
            double rightTargetVelocity =
                    rightTargetRPM * TICKS_PER_REV / 60.0;

            // Set right shooter motor velocity
            rightShooter.setVelocity(rightTargetVelocity);

            // =====================================
            // CONTROLLER 2: INTAKES
            // =====================================

            // FIRST INTAKE
            // Right bumper = forward
            // Right trigger = reverse

            if (gamepad2.right_bumper) {
                intakeFirst.setPower(1.0);
            } else if (gamepad2.right_trigger > 0.1) {
                intakeFirst.setPower(-1.0);
            } else {
                intakeFirst.setPower(0.0);
            }

            // SECOND INTAKE
            // Left bumper = forward
            // Left trigger = reverse

            if (gamepad2.left_bumper) {
                intakeSecond.setPower(1.0);
            } else if (gamepad2.left_trigger > 0.1) {
                intakeSecond.setPower(-1.0);
            } else {
                intakeSecond.setPower(0.0);
            }

            // =====================================
            // CONTROLLER 2: FLOWER MECHANISM
            // =====================================

            // FLOWER MECHANISM (NOT WIRED YET)

            /*
            // Y = move up
            // A = move down

            if (gamepad2.y) {
                flowerMotor.setPower(0.5);
            } else if (gamepad2.a) {
                flowerMotor.setPower(-0.5);
            } else {
                flowerMotor.setPower(0.0);
            }
            */

            // =====================================
            // SHOOTER RPM TELEMETRY
            // =====================================

            // LEFT SHOOTER (NOT WIRED YET)

            /*
            double leftActualRPM =
                    (leftShooter.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Left Target RPM", "%.0f", leftTargetRPM);
            telemetry.addData("Left Actual RPM", "%.0f", leftActualRPM);
            */

            // RIGHT SHOOTER (CONNECTED)

            double rightActualRPM =
                    (rightShooter.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Right Target RPM", "%.0f", rightTargetRPM);
            telemetry.addData("Right Actual RPM", "%.0f", rightActualRPM);

            telemetry.update();
        }

        // =====================================
        // STOP ALL MOTORS WHEN OPMODE ENDS
        // =====================================

        driveCommand.end();

        // LEFT SHOOTER (NOT WIRED YET)

        /*
        leftShooter.setPower(0);
        */

        // RIGHT SHOOTER

        rightShooter.setPower(0);

        // INTAKES

        intakeFirst.setPower(0);
        intakeSecond.setPower(0);

        // FLOWER MECHANISM (NOT WIRED YET)

        /*
        flowerMotor.setPower(0);
        */
    }
}
