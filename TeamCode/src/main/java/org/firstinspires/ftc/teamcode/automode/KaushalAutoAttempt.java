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
    private static final double SHOOT_RPM = 2750.0; // Tune to your desired shot speed
    private static final double FLOWER_MIN_POSITION = 0.0240;

    // Hardcoded drive/strafe tuning constants (tune these on your field!)
    private static final double DRIVE_SPEED = 0.45;
    private static final double STRAFE_SPEED = 0.50;

    // Example durations in milliseconds — adjust based on real field distance
    private static final long STRAFE_TO_1A_MS = 1100;
    private static final long FORWARD_TO_1A_MS = 600;
    private static final long INTAKE_RUN_MS = 1500;
    private static final long BACK_FROM_1A_MS = 600;
    private static final long STRAFE_BACK_TO_SHOT_MS = 1100;

    // Timing for spinning up shooter and feeding/shooting balls
    private static final long SHOOTER_SPINUP_MS = 900;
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

    private void setIntakes(double power) {
        intakeFirst.setPower(power);
        intakeSecond.setPower(power);
    }

    private void stopAll() {
        drive.stop();
        leftShooter.setPower(0.0);
        setIntakes(0.0);
    }

    private void runDriveStep(String status, double forward, double strafe, double turn, long durationMs) {
        telemetry.addData("Auto Step", status);
        telemetry.update();

        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime) < durationMs) {
            drive.drive(forward, strafe, turn);
            idle();
        }
        drive.stop();
    }

    private void shootSequence(String label) {
        telemetry.addData("Auto Step", label + " (Spinning Up)");
        telemetry.update();

        double targetTicksPerSec = rpmToTicksPerSecond(SHOOT_RPM);
        leftShooter.setVelocity(targetTicksPerSec);

        long spinStart = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - spinStart) < SHOOTER_SPINUP_MS) {
            telemetry.addData("Auto Step", label + " (Spinning Up)");
            telemetry.addData("Target RPM", "%.0f", SHOOT_RPM);
            telemetry.addData("Actual RPM", "%.0f", getActualRPM(leftShooter));
            telemetry.update();
            idle();
        }

        // Feed balls into shooter using both intakes forward
        long feedStart = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - feedStart) < SHOOT_FEED_MS) {
            setIntakes(1.0);
            telemetry.addData("Auto Step", label + " (Shooting)");
            telemetry.addData("Target RPM", "%.0f", SHOOT_RPM);
            telemetry.addData("Actual RPM", "%.0f", getActualRPM(leftShooter));
            telemetry.update();
            idle();
        }

        setIntakes(0.0);
        leftShooter.setPower(0.0);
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

        telemetry.addData("Status", "Blue 1C Auto Ready");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            return;
        }

        // 1. Shoot initial pre-loaded balls from starting position (1C)
        shootSequence("Initial Shot (1C)");

        // 2. Move toward tile 1A (verify strafe sign: +strafe is right, -strafe is left)
        runDriveStep("Strafing toward 1A", 0.0, -STRAFE_SPEED, 0.0, STRAFE_TO_1A_MS);
        runDriveStep("Driving forward to 1A", DRIVE_SPEED, 0.0, 0.0, FORWARD_TO_1A_MS);

        // 3. Pick up balls on tile 1A
        telemetry.addData("Auto Step", "Intaking balls at 1A");
        telemetry.update();
        setIntakes(1.0);
        long intakeStart = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - intakeStart) < INTAKE_RUN_MS) {
            idle();
        }
        setIntakes(0.0);

        // 4. Return to shooting line
        runDriveStep("Backing up from 1A", -DRIVE_SPEED, 0.0, 0.0, BACK_FROM_1A_MS);
        runDriveStep("Strafing back to shot position", 0.0, STRAFE_SPEED, 0.0, STRAFE_BACK_TO_SHOT_MS);

        // 5. Shoot the newly intaked balls
        shootSequence("Second Shot (After 1A)");

        stopAll();
        telemetry.addData("Auto Step", "Complete");
        telemetry.update();
    }
}