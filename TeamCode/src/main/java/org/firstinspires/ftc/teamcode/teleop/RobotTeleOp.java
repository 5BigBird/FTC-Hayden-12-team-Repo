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

        // Initialize shooter and intake motors
        DcMotorEx leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        DcMotorEx rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");

        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        waitForStart();

        while (opModeIsActive()) {
            // Controller 1: Drivetrain movement
            driveCommand.execute();

            // Controller 2: Left/Right shooters and intake
            leftShooter.setPower(gamepad2.left_trigger);
            rightShooter.setPower(gamepad2.right_trigger);
            intakeMotor.setPower(gamepad2.left_stick_y);

            // Calculate shooter RPM telemetry
            double ticksPerSec = leftShooter.getVelocity();
            double currentRPM = (ticksPerSec / TICKS_PER_REV) * 60.0;

            telemetry.addData("Left Shooter RPM", String.format("%.1f", currentRPM));
            telemetry.addData("Right Shooter RPM", String.format("%.1f", (rightShooter.getVelocity() / TICKS_PER_REV) * 60.0));
            telemetry.update();
        }

        driveCommand.end();
    }
}