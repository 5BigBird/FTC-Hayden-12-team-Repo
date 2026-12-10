package org.firstinspires.ftc.teamcode.automode;

import android.content.Context;
import android.content.SharedPreferences;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import java.util.ArrayList;
import java.util.List;

/** Team 22034 | SDK 12 | Camera-free. Add alongside the existing OpModes. */
@Autonomous(name = "ZENTRA | BioBuzz Competition", group = "ZENTRA")
public class KaushalAutoAttempt extends LinearOpMode {
    // Exact values from RobotTeleOp and KaushalAutoAttempt.
    static final double TICKS_PER_REV = 28.0;
    static final int AUTO_RPM = 2500, MID_RPM = 2750, FAR_RPM = 3400;
    static final double FLOWER_MIN = 0.0240;
    static final long FEED_ON_MS = 1400; // existing total feed time; validate with four pollen
    static final long SPIN_LIMIT_MS = 4000;
    // New control parameters, intentionally conservative starting values.
    static final long HARD_STOP_MS = 29200;
    static final int POSITION_TOL = 18;
    static final double RPM_READY_BAND = 125, RPM_DROP_BAND = 200;
    static final long READY_MS = 150, FEED_WALL_MS = 3500;
    static final String PREFS = "zentra_biobuzz_routes_v1";
    static final String[] SLOTS = {"RED_A", "RED_B", "BLUE_A", "BLUE_B"};
    // A/B are team-defined initial cell/starting pose presets, not official field labels.
    static final int MOVE = 1, SHOT = 2, INTAKE = 3, PARK = 4, WAIT = 5;
    static final int MAX_STEPS = 32;
    static final class Step {
        final int kind, ms, value;
        final int[] ticks;
        Step(int kind, int ms, int value, int... ticks) {
            this.kind = kind; this.ms = ms; this.value = value;
            this.ticks = ticks.length == 4 ? ticks.clone() : new int[4];
        }
        String encode() {
            return kind + "," + ms + "," + value + "," + ticks[0] + "," + ticks[1] + "," + ticks[2] + "," + ticks[3];
        }
        static Step decode(String s) {
            String[] p = s.split(",");
            if (p.length != 7) throw new IllegalArgumentException("route format");
            return new Step(Integer.parseInt(p[0]), Integer.parseInt(p[1]), Integer.parseInt(p[2]),
                    Integer.parseInt(p[3]), Integer.parseInt(p[4]), Integer.parseInt(p[5]), Integer.parseInt(p[6]));
        }
    }
    static SharedPreferences prefs(Context context) { return context.getSharedPreferences(PREFS, Context.MODE_PRIVATE); }
    static List<Step> load(Context context, int slot) {
        List<Step> result = new ArrayList<>();
        try {
            String data = prefs(context).getString(SLOTS[slot], "");
            if (!data.isEmpty()) for (String s : data.split(";")) result.add(Step.decode(s));
        } catch (RuntimeException e) { result.clear(); }
        if (!valid(result)) result.clear();
        return result;
    }
    static boolean save(Context context, int slot, List<Step> route) {
        if (!valid(route)) return false;
        StringBuilder b = new StringBuilder();
        for (Step s : route) b.append(s.encode()).append(';');
        return prefs(context).edit().putString(SLOTS[slot], b.toString()).commit();
    }
    static boolean valid(List<Step> route) {
        if (route.isEmpty() || route.size() > MAX_STEPS) return false;
        boolean shot = false, park = false, parkMove = false;
        for (Step s : route) {
            switch (s.kind) {
                case MOVE:
                    if (s.ms < 100 || s.ms > 7000 || s.value < 15 || s.value > 75) return false;
                    int max = 0;
                    for (int tick : s.ticks) { if (tick < -20000 || tick > 20000) return false; max = Math.max(max, Math.abs(tick)); }
                    if (max < 25) return false;
                    if (park) parkMove = true;
                    break;
                case SHOT:
                    if (park || (s.value != AUTO_RPM && s.value != MID_RPM && s.value != FAR_RPM)) return false;
                    shot = true; break;
                case INTAKE:
                    if (s.value != 0 && s.value != 1) return false;
                    if (park && s.value == 1) return false;
                    break;
                case PARK:
                    if (park || !shot) return false;
                    park = true; break;
                case WAIT:
                    if (s.ms < 100 || s.ms > 2000) return false;
                    break;
                default: return false;
            }
        }
        return shot && park && parkMove;
    }
    static DcMotor[] wheels(DriveSubsystem d) {
        return new DcMotor[]{d.frontLeft, d.frontRight, d.backLeft, d.backRight};
    }
    static int[] positions(DcMotor[] wheels) {
        int[] p = new int[4];
        for (int i = 0; i < 4; i++) p[i] = wheels[i].getCurrentPosition();
        return p;
    }
    static int moveLimit(Step s) { return Math.min(9500, (int)(s.ms * 1.65 + 650)); }
    static long estimate(Step s) {
        switch (s.kind) {
            case MOVE: return moveLimit(s);
            case SHOT: return SPIN_LIMIT_MS + FEED_WALL_MS;
            case WAIT: return s.ms;
            default: return 0;
        }
    }
    private DriveSubsystem drive;
    private DcMotor[] motors;
    private DcMotorEx shooter;
    private DcMotor intakeFirst, intakeSecond;
    private Servo flower;
    private long matchStart;
    private long deadline = HARD_STOP_MS;
    private int commandedRpm = 0;
    private String status = "INIT";
    private long lastTelemetry;
    private long now() { return System.nanoTime() / 1000000L; }
    private long elapsed() { return now() - matchStart; }
    private boolean active() { return opModeIsActive() && elapsed() < deadline && elapsed() < HARD_STOP_MS; }
    private void initHardware() {
        drive = new DriveSubsystem(); drive.init(hardwareMap); // exact four names and directions
        motors = wheels(drive);
        for (DcMotor m : motors) { m.setPower(0); m.setMode(DcMotor.RunMode.RUN_USING_ENCODER); }
        shooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setPower(0); shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeFirst = hardwareMap.get(DcMotor.class, "intake_first");
        intakeFirst.setDirection(DcMotor.Direction.FORWARD);
        intakeSecond = hardwareMap.get(DcMotor.class, "intake_second");
        intakeSecond.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{intakeFirst, intakeSecond}) {
            m.setPower(0); m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        flower = hardwareMap.get(Servo.class, "flower_servo"); flower.setPosition(FLOWER_MIN);
    }
    private void spin(int rpm) {
        if (commandedRpm != rpm) { shooter.setVelocity(rpm * TICKS_PER_REV / 60.0); commandedRpm = rpm; }
    }
    private void stopShooter() { if (shooter != null) shooter.setPower(0); commandedRpm = 0; }
    private double rpm() { return shooter.getVelocity() * 60.0 / TICKS_PER_REV; }
    private void stopAll() {
        if (motors != null) for (DcMotor m : motors) {
            m.setPower(0); m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (intakeFirst != null) intakeFirst.setPower(0);
        if (intakeSecond != null) intakeSecond.setPower(0);
        stopShooter();
    }
    private void report() {
        long t = now();
        if (t - lastTelemetry < 100) return;
        lastTelemetry = t;
        telemetry.addData("Step", status);
        telemetry.addData("Time left", "%.1f", Math.max(0, 30000-elapsed()) / 1000.0);
        telemetry.addData("RPM target/actual", "%d / %.0f", commandedRpm, rpm());
        telemetry.update();
    }
    private boolean pause(long ms) {
        long end = now() + ms;
        while (active() && now() < end) { report(); idle(); }
        return active();
    }
    /** Gate feeding on measured flywheel speed, not an arbitrary four-second sleep. */
    private boolean shoot(int target) {
        status = "Spin / recover for " + target + " RPM";
        spin(target); intakeFirst.setPower(1); intakeSecond.setPower(0);
        long end = now() + SPIN_LIMIT_MS, stable = -1;
        while (active() && now() < end) {
            long t = now();
            if (Math.abs(rpm() - target) <= RPM_READY_BAND) {
                if (stable < 0) stable = t;
                if (t - stable >= READY_MS) break;
            } else stable = -1;
            report(); idle();
        }
        if (!active() || stable < 0 || now()-stable < READY_MS) { intakeFirst.setPower(0); intakeSecond.setPower(0); return false; }
        status = "Feeding at regulated RPM";
        long feedEnd = now() + FEED_WALL_MS, last = now(), delivered = 0;
        boolean feeding = true;
        try {
            intakeSecond.setPower(1.0);
            while (active() && now() < feedEnd && delivered < FEED_ON_MS) {
                long t = now();
                if (feeding) delivered += t-last;
                last = t;
                double error = Math.abs(rpm()-target);
                if (feeding && error > RPM_DROP_BAND) feeding = false;
                else if (!feeding && error <= RPM_READY_BAND) feeding = true;
                intakeSecond.setPower(feeding ? 1.0 : 0.0);
                report(); idle();
            }
            return delivered >= FEED_ON_MS && active(); // feed time, not confirmed balls or tips
        } finally { intakeSecond.setPower(0); intakeFirst.setPower(0); }
    }
    /** Replay the actual four measured encoder deltas, with per-wheel ramp and stall cutoff. */
    private boolean move(Step s, int[] target) {
        int[] start = positions(motors), lastError = new int[4], travel = new int[4];
        long[] lastProgress = new long[4];
        int maxDelta = 0;
        long begin = now();
        for (int i=0;i<4;i++) {
            target[i] += s.ticks[i]; // cumulative targets reduce accumulated encoder endpoint error
            travel[i] = Math.abs(target[i]-start[i]);
            maxDelta = Math.max(maxDelta, travel[i]);
            lastError[i] = travel[i]; lastProgress[i] = begin;
            motors[i].setTargetPosition(target[i]);
        }
        for (DcMotor m : motors) m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        long end = begin + moveLimit(s);
        try {
            while (active() && now() < end) {
                long t = now(); int maxError = 0; boolean done = true;
                int[] errors = new int[4];
                for (int i=0;i<4;i++) {
                    errors[i] = Math.abs(target[i]-motors[i].getCurrentPosition());
                    maxError = Math.max(maxError, errors[i]);
                    if (errors[i] > POSITION_TOL) done = false;
                    if (lastError[i]-errors[i] >= 5) { lastError[i]=errors[i]; lastProgress[i]=t; }
                    if (errors[i] > POSITION_TOL && t-lastProgress[i] > 700) {
                        status = "Encoder stall: wheel " + i; return false;
                    }
                }
                if (done) return true;
                double cap = s.value/100.0;
                double ramp = Math.min(1, Math.max(0.40, (t-begin)/250.0));
                double brake = Math.min(1, Math.max(0.35, maxError/220.0));
                for (int i=0;i<4;i++) {
                    double fraction = travel[i]/(double)Math.max(1,maxDelta);
                    motors[i].setPower(errors[i] <= POSITION_TOL ? 0 : Math.min(cap, Math.max(0.13, cap*ramp*brake*fraction)));
                }
                report(); idle();
            }
            return false;
        } finally {
            for (DcMotor m : motors) { m.setPower(0); m.setMode(DcMotor.RunMode.RUN_USING_ENCODER); }
        }
    }
    private int nextRpm(List<Step> route, int from) {
        for (int i=from;i<route.size();i++) {
            if (route.get(i).kind == PARK) break;
            if (route.get(i).kind == SHOT) return route.get(i).value;
        }
        return 0;
    }
    private boolean replay(List<Step> route) {
        int parkIndex = 0;
        while (route.get(parkIndex).kind != PARK) parkIndex++;
        long parkBudget = 200;
        for (int i=parkIndex+1;i<route.size();i++) parkBudget += estimate(route.get(i));
        // Reserve the taught parking path; cannot safely skip to it from an unknown pose.
        if (parkBudget >= HARD_STOP_MS) { status="Park route too long"; return false; }
        deadline = HARD_STOP_MS-parkBudget;
        int target = nextRpm(route, 0); if (target != 0) spin(target);
        int[] cumulativeTarget = positions(motors);
        for (int i=0;i<route.size();i++) {
            Step s = route.get(i);
            if (s.kind == PARK) {
                deadline = HARD_STOP_MS; stopShooter(); intakeFirst.setPower(0); intakeSecond.setPower(0);
                status="Park phase"; continue;
            }
            if (!active()) { status="Time budget exhausted before safe waypoint"; return false; }
            status = "Route step " + (i+1) + "/" + route.size();
            boolean ok = true;
            switch (s.kind) {
                case MOVE: ok = move(s,cumulativeTarget); break;
                case SHOT:
                    ok = shoot(s.value);
                    // A failed feed is not a motion failure. Do not attempt more blind shots.
                    if (!ok && i+1<route.size() && route.get(i+1).kind==PARK && opModeIsActive() && elapsed()<HARD_STOP_MS) {
                        ok=true; // position unchanged: parking route remains valid
                        intakeFirst.setPower(0); intakeSecond.setPower(0);
                    } else if (!ok) { status="Shot incomplete; stopping route safely"; return false; }
                    int next = nextRpm(route,i+1); if (next != 0) spin(next); else stopShooter();
                    break;
                case INTAKE: intakeFirst.setPower(s.value); break;
                case WAIT: ok = pause(s.ms); break;
                default: return false;
            }
            if (!ok) return false;
        }
        status="Taught route complete (verify scoring visually)"; return true;
    }
    /** Source route retained for initial supervised testing, not a calibrated competition path. */
    private boolean timed(String label,double f,double s,double r,long ms) {
        status=label; long end=now()+ms;
        try { while(active() && now()<end) { drive.drive(f,s,r); report(); idle(); } return active(); }
        finally { drive.stop(); }
    }
    private boolean baseline(boolean cycle) {
        spin(AUTO_RPM);
        if (!timed("C1 nudge (original)",.25,0,0,180) || !shoot(AUTO_RPM)) return false;
        if (!cycle) { status="Preload test complete; no taught park"; return true; }
        // Original KaushalAutoAttempt local route, no assumed park or tip detection.
        intakeFirst.setPower(1);
        if (!timed("Original right turn",0,0,.45,650)) return false;
        if (!timed("Original right strafe",0,.50,0,750)) return false;
        if (!timed("Original reverse to A1",-.45,0,0,1400) || !pause(600)) return false;
        if (!timed("Original return",.45,0,0,1400)) return false;
        if (!timed("Original left turn",0,0,-.45,650)) return false;
        if (!timed("Original second nudge",.25,0,0,180)) return false;
        // Explicit practice-only selection: second aim may be wrong if hive tipped.
        if (!shoot(AUTO_RPM)) return false;
        status="Original two-feed test complete; no taught park"; return true;
    }
    @Override public void runOpMode() {
        try {
            initHardware();
            int slot=0, mode=0; // 0=taught; 1=preload test; 2=original two-feed practice
            boolean prevLeft=false, prevRight=false;
            List<Step> route=load(hardwareMap.appContext,slot);
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.dpad_left && !prevLeft) { slot=(slot+3)%4; route=load(hardwareMap.appContext,slot); }
                if (gamepad1.dpad_right && !prevRight) { slot=(slot+1)%4; route=load(hardwareMap.appContext,slot); }
                prevLeft=gamepad1.dpad_left; prevRight=gamepad1.dpad_right;
                if (gamepad1.a) mode=0;
                if (gamepad1.x) mode=1;
                if (gamepad1.y) mode=2;
                telemetry.addData("Selected slot",SLOTS[slot]);
                telemetry.addData("Mode",mode==0?"TAUGHT COMPETITION":mode==1?"PRELOAD PRACTICE":"TWO-FEED PRACTICE");
                telemetry.addData("Saved steps",route.size());
                telemetry.addLine("Dpad L/R slot; A taught; X preload test; Y old route test");
                if (mode==0 && route.isEmpty()) telemetry.addLine("No valid route: will NOT move. Record with ZENTRA Teach.");
                if (mode!=0) telemetry.addLine("Practice only: verify clearance and HIVE aim before running.");
                telemetry.update(); idle();
            }
            if (isStopRequested()) return;
            matchStart=now(); deadline=HARD_STOP_MS;
            boolean ok;
            if (mode==0) { if (route.isEmpty()) { status="No saved route"; return; } ok=replay(route); }
            else ok=baseline(mode==2);
            if (!ok) status="Stopped: " + status;
        } finally {
            stopAll(); telemetry.addData("Result",status); telemetry.update();
        }
    }
}

