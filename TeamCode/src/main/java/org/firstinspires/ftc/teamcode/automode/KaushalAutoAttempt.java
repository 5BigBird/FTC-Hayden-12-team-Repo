package org.firstinspires.ftc.teamcode.automode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@Autonomous(name = "Kaushal 1 tip Auto", group = "Autonomous")
public class KaushalAutoAttempt extends LinearOpMode {

    // Shooter & intake configuration (matching RobotTeleOp)
    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOT_RPM = 2500.0; // Tune to your desired shot speed
    private static final double FLOWER_MIN_POSITION = 0.0240;

    // Hardcoded drive/strafe/turn speeds (tune these on your field!)
    private static final double DRIVE_SPEED = 0.45;
    private static final double SHOOT_DRIVE_SPEED = 0.25;
    private static final double STRAFE_SPEED = 0.50;
    private static final double TURN_SPEED = 0.45;

    // Example durations in milliseconds — tune each one on your real field!
    private static final long MOVE_UP_TO_SHOOT_MS = 180; // Teeny tiny forward nudge before shooting
    private static final long TURN_90_MS = 650;          // Time for 90-degree turn
    private static final long STRAFE_TO_WALL_MS = 750;   // Strafe right until flush against wall
    private static final long BACKWARD_TO_1A_MS = 1400;  // Drive backward (intakes in back) to tile 1A
    private static final long INTAKE_SETTLE_MS = 600;    // Extra time on 1A to finish pulling balls in
    private static final long FORWARD_TO_C1_MS = 1400;   // Drive forward along wall back to tile C1

    // Timing for spinning up shooter (4.0s settle time) and feeding/shooting balls
    private static final long SHOOTER_SPINUP_MS = 4000;
    private static final long SHOOT_FEED_MS = 1400;

    private DcMotorEx leftShooter;
    private DcMotor intakeFirst;
    private DcMotor intakeSecond;
    private Servo flowerServo;
    private DriveSubsystem drive;

    private double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    private double getActualRPM(DcMotorEx motor) {
        return motor.getVelocity() / TICKS_PER_REV * 60.0;
    }

    // Keep intakeFirst continuously intaking; control intakeSecond strictly for feeding shots
    private void keepFirstIntakeRunning() {
        intakeFirst.setPower(1.0);
    }

    private void setSecondIntake(double power) {
        intakeSecond.setPower(power);
    }

    private void stopAll() {
        drive.stop();
        leftShooter.setPower(0.0);
        intakeFirst.setPower(0.0);
        intakeSecond.setPower(0.0);
    }

    private void runDriveStep(String status, double forward, double strafe, double turn, long durationMs) {
        telemetry.addData("Auto Step", status);
        telemetry.update();

        keepFirstIntakeRunning();
        setSecondIntake(0.0);

        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime) < durationMs) {
            keepFirstIntakeRunning();
            drive.drive(forward, strafe, turn);
            idle();
        }
        drive.stop();
    }

    private void shootSequence(String label) {
        telemetry.addData("Auto Step", label + " (Spinning Up 4.0s)");
        telemetry.update();

        keepFirstIntakeRunning();
        setSecondIntake(0.0); // Keep 2nd intake off while shooter spins up

        double targetTicksPerSec = rpmToTicksPerSecond(SHOOT_RPM);
        leftShooter.setVelocity(targetTicksPerSec);

        long spinStart = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - spinStart) < SHOOTER_SPINUP_MS) {
            keepFirstIntakeRunning();
            setSecondIntake(0.0);
            telemetry.addData("Auto Step", label + " (Spinning Up)");
            telemetry.addData("Target RPM", "%.0f", SHOOT_RPM);
            telemetry.addData("Actual RPM", "%.0f", getActualRPM(leftShooter));
            telemetry.update();
            idle();
        }

        // Shooter is fired up: turn on 2nd intake to push balls into shooter
        long feedStart = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - feedStart) < SHOOT_FEED_MS) {
            keepFirstIntakeRunning();
            setSecondIntake(1.0);
            telemetry.addData("Auto Step", label + " (Feeding & Shooting)");
            telemetry.addData("Target RPM", "%.0f", SHOOT_RPM);
            telemetry.addData("Actual RPM", "%.0f", getActualRPM(leftShooter));
            telemetry.update();
            idle();
        }

        setSecondIntake(0.0);
        leftShooter.setPower(0.0);
        keepFirstIntakeRunning();
    }

    @Override
    public void runOpMode() {
        drive = new DriveSubsystem();
        drive.init(hardwareMap);

        leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        leftShooter.setDirection(DcMotor.Direction.REVERSE);
        leftShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeFirst = hardwareMap.get(DcMotor.class, "intake_first");
        intakeFirst.setDirection(DcMotor.Direction.FORWARD);

        intakeSecond = hardwareMap.get(DcMotor.class, "intake_second");
        intakeSecond.setDirection(DcMotor.Direction.REVERSE);

        flowerServo = hardwareMap.get(Servo.class, "flower_servo");
        flowerServo.setPosition(FLOWER_MIN_POSITION);

        telemetry.addData("Status", "Kaushal 1 tip Auto Ready");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            return;
        }

        // Start 1st intake continuously once Auto begins
        keepFirstIntakeRunning();

        // 1. Move up a teeny tiny bit and shoot initial pre-loaded balls from C1
        runDriveStep("Moving up slightly for initial shot", SHOOT_DRIVE_SPEED, 0.0, 0.0, MOVE_UP_TO_SHOOT_MS);
        shootSequence("Initial Shot (C1)");

        // 2. Turn 90 degrees right so rear intakes face tile 1A
        runDriveStep("Turning 90 deg right", 0.0, 0.0, TURN_SPEED, TURN_90_MS);

        // 3. Strafe right all the way against the wall
        runDriveStep("Strafing right against wall", 0.0, STRAFE_SPEED, 0.0, STRAFE_TO_WALL_MS);

        // 4. Drive backward (rear intakes leading) all the way to tile 1A
        runDriveStep("Driving backward to tile 1A", -DRIVE_SPEED, 0.0, 0.0, BACKWARD_TO_1A_MS);

        // Brief pause on 1A so 1st intake finishes pulling balls in
        telemetry.addData("Auto Step", "Collecting balls at 1A");
        telemetry.update();
        long intakeStart = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - intakeStart) < INTAKE_SETTLE_MS) {
            keepFirstIntakeRunning();
            setSecondIntake(0.0);
            idle();
        }

        // 5. Move forward all the way back to tile C1
        runDriveStep("Driving forward to tile C1", DRIVE_SPEED, 0.0, 0.0, FORWARD_TO_C1_MS);

        // 6. Turn 90 degrees left to face shooting target again
        runDriveStep("Turning 90 deg left", 0.0, 0.0, -TURN_SPEED, TURN_90_MS);

        // 7. Move up a teeny tiny bit and run the same shooting sequence
        runDriveStep("Moving up slightly for second shot", SHOOT_DRIVE_SPEED, 0.0, 0.0, MOVE_UP_TO_SHOOT_MS);
        shootSequence("Second Shot (After 1A)");

        stopAll();
        telemetry.addData("Auto Step", "Complete");
        telemetry.update();
    }
}