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

    // Hardcoded drive/strafe tuning constants (tune these on your field!)
    private static final double DRIVE_SPEED = 0.45;
    private static final double SHOOT_DRIVE_SPEED = 0.30;
    private static final double STRAFE_SPEED = 0.50;

    // Example durations in milliseconds — adjust based on real field distance
    private static final long MOVE_UP_TO_SHOOT_MS = 350;
    private static final long STRAFE_TO_1A_MS = 1100;
    private static final long FORWARD_TO_1A_MS = 600;
    private static final long INTAKE_RUN_MS = 1500;
    private static final long BACK_FROM_1A_MS = 600;
    private static final long STRAFE_BACK_TO_SHOT_MS = 1100;

    // Timing for spinning up shooter (3.0s settle time) and feeding/shooting balls
    private static final long SHOOTER_SPINUP_MS = 3000;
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
        telemetry.addData("Auto Step", label + " (Spinning Up 3.0s)");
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

        // 1. Move up slightly, then shoot initial pre-loaded balls from starting area (1C)
        runDriveStep("Moving up slightly for initial shot", SHOOT_DRIVE_SPEED, 0.0, 0.0, MOVE_UP_TO_SHOOT_MS);
        shootSequence("Initial Shot (1C)");

        // 2. Move toward tile 1A (verify strafe sign: +strafe is right, -strafe is left)
        runDriveStep("Strafing toward 1A", 0.0, -STRAFE_SPEED, 0.0, STRAFE_TO_1A_MS);
        runDriveStep("Driving forward to 1A", DRIVE_SPEED, 0.0, 0.0, FORWARD_TO_1A_MS);

        // 3. Collect balls on tile 1A with 1st intake only (keep 2nd intake off until shooter spins up)
        telemetry.addData("Auto Step", "Collecting balls at 1A");
        telemetry.update();
        keepFirstIntakeRunning();
        setSecondIntake(0.0);
        long intakeStart = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - intakeStart) < INTAKE_RUN_MS) {
            keepFirstIntakeRunning();
            idle();
        }

        // 4. Return to shooting line and move up slightly before shooting
        runDriveStep("Backing up from 1A", -DRIVE_SPEED, 0.0, 0.0, BACK_FROM_1A_MS);
        runDriveStep("Strafing back to shot position", 0.0, STRAFE_SPEED, 0.0, STRAFE_BACK_TO_SHOT_MS);
        runDriveStep("Moving up slightly for second shot", SHOOT_DRIVE_SPEED, 0.0, 0.0, MOVE_UP_TO_SHOOT_MS);

        // 5. Spin up shooter for 3s, then push balls in with 2nd intake
        shootSequence("Second Shot (After 1A)");

        stopAll();
        telemetry.addData("Auto Step", "Complete");
        telemetry.update();
    }
}