package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class RobotTeleOp extends LinearOpMode {

    static final double GEAR_RATIO = 3.0;
    static final double TICKS_PER_REV = 28.0 * GEAR_RATIO;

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

        // Initialize motors
        DcMotorEx leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        DcMotorEx rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");
        DcMotor intakeFirst = hardwareMap.get(DcMotor.class, "intake_first");
        DcMotor intakeSecond = hardwareMap.get(DcMotor.class, "intake_second");
        DcMotor flowerMotor = hardwareMap.get(DcMotor.class, "flower_motor");

        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        waitForStart();

        while (opModeIsActive()) {
            // Controller 1: Drivetrain movement
            driveCommand.execute();

            // Controller 2: Shooters (Joysticks)
            leftShooter.setPower(-gamepad2.left_stick_y);
            rightShooter.setPower(-gamepad2.right_stick_y);

            // Controller 2: Intakes (Bumpers)
            if (gamepad2.right_bumper) {
                intakeFirst.setPower(1.0);
            } else {
                intakeFirst.setPower(0.0);
            }

            if (gamepad2.left_bumper) {
                intakeSecond.setPower(1.0);
            } else {
                intakeSecond.setPower(0.0);
            }

            // Controller 2: Flower mechanism (Y and A buttons)
            if (gamepad2.y) {
                flowerMotor.setPower(0.5);
            } else if (gamepad2.a) {
                flowerMotor.setPower(-0.5);
            } else {
                flowerMotor.setPower(0.0);
            }

            // Calculate and display shooter RPM telemetry
            double leftTicksPerSec = leftShooter.getVelocity();
            double leftRPM = (leftTicksPerSec / TICKS_PER_REV) * 60.0;

            double rightTicksPerSec = rightShooter.getVelocity();
            double rightRPM = (rightTicksPerSec / TICKS_PER_REV) * 60.0;

            telemetry.addData("Left Shooter RPM", String.format("%.1f", leftRPM));
            telemetry.addData("Right Shooter RPM", String.format("%.1f", rightRPM));
            telemetry.update();
        }

        driveCommand.end();
    }
}