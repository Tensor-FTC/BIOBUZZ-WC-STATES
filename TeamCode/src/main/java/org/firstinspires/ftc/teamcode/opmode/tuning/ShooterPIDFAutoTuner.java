package org.firstinspires.ftc.teamcode.opmode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * Tunes shooterF, shooterS, shooterP and shooterBangBangThreshold by itself in about 3 minutes, no balls:
 *  1. Checks both motors push the same way and the encoder reads.
 *  2. F and S: holds a few speeds and fits the power each one takes (power = S + F * velocity).
 *  3. P and bang-bang: drops the wheel by dipVelocity (like a ball does) and times how fast each setting
 *     recovers. Overshoot, wobble and steady error all cost points.
 *  4. Races the winner against your current gains, and only suggests the new ones if they win.
 * The new gains stay live until the robot restarts. STOP at any time puts the old ones back.
 */
@Config
@TeleOp(name = "Shooter PIDF Auto Tuner", group = "Tuning")
public class ShooterPIDFAutoTuner extends LinearOpMode {

    public static double dipVelocity = 150;
    public static int repeats = 3;
    public static double recoveredWithin = 30;
    public static double worthChanging = 0.03;
    public static double lowBatteryVolts = 12.2;
    // Runs at TeleOp's loop speed: gains tuned in a faster loop can wobble in TeleOp
    public static double loopMs = 20;

    private Robot robot;
    private ShooterSubsystem shooter;
    private Telemetry dash;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();
    private final StringBuilder log = new StringBuilder();
    private double lastVelocity = 0;
    private int dropouts = 0;

    private static class Aborted extends RuntimeException {
        Aborted(String message) {
            super(message);
        }
    }

    private static class Gains {
        final double f, s, p, i, d, bang;

        Gains(double f, double s, double p, double bang) {
            this(f, s, p, 0, 0, bang);
        }

        Gains(double f, double s, double p, double i, double d, double bang) {
            this.f = f;
            this.s = s;
            this.p = p;
            this.i = i;
            this.d = d;
            this.bang = bang;
        }

        static Gains current() {
            return new Gains(Constants.shooterF, Constants.shooterS, Constants.shooterP,
                    Constants.shooterI, Constants.shooterD, Constants.shooterBangBangThreshold);
        }

        void apply() {
            Constants.shooterF = f;
            Constants.shooterS = s;
            Constants.shooterP = p;
            Constants.shooterI = i;
            Constants.shooterD = d;
            Constants.shooterBangBangThreshold = bang;
        }

        String paste() {
            return String.format(Locale.US, "public static double shooterP = %.5f;\n"
                    + "public static double shooterI = 0;\n"
                    + "public static double shooterD = 0;\n"
                    + "public static double shooterF = %.6f;\n"
                    + "public static double shooterS = %.4f;\n"
                    + "public static double shooterBangBangThreshold = %.0f;", p, f, s, bang);
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "F %.6f  S %.4f  P %.5f  bang %.0f", f, s, p, bang);
        }
    }

    // How one setting did, averaged over its tests
    private static class Result {
        Gains gains;
        double recoverSec, overshoot, wobble, steadyError;
        int tests = 0;

        void add(double recoverSec, double overshoot, double wobble, double steadyError) {
            tests++;
            this.recoverSec += (recoverSec - this.recoverSec) / tests;
            this.overshoot += (overshoot - this.overshoot) / tests;
            this.wobble += (wobble - this.wobble) / tests;
            this.steadyError += (Math.abs(steadyError) - this.steadyError) / tests;
        }

        // Seconds, lower is better. Small overshoot and wobble are just the encoder's steps.
        double score() {
            return recoverSec + 0.01 * Math.max(0, overshoot - 20) + 0.01 * Math.max(0, wobble - 8) + 0.005 * steadyError;
        }

        boolean unstable() {
            return overshoot > 80 || wobble > 35;
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "recovers in %.2f s, %.0f over, wobble %.0f, steady error %.0f",
                    recoverSec, overshoot, wobble, steadyError);
        }
    }

    @Override
    public void runOpMode() {
        robot = Robot.getInstance();
        robot.initialize(hardwareMap, telemetry);
        shooter = robot.shooterSubsystem;
        dash = robot.telemetry;

        dash.addLine("===== SHOOTER PIDF AUTO TUNER =====");
        dash.addLine("Full battery. Take all the balls OUT. Keep hands away from the flywheel.");
        dash.addLine("START spins it up by itself for about 3 minutes.");
        dash.update();
        waitForStart();
        if (isStopRequested()) return;

        runTimer.reset();
        String result = tune();
        if (isStopRequested()) return;

        // Shown once and never updated, so it can be selected and copied on Dashboard
        sleep(500);
        for (String line : result.split("\n")) dash.addLine(line);
        dash.addLine("");
        dash.addLine("EVERY TEST");
        for (String line : log.toString().split("\n")) dash.addLine(line);
        dash.update();
        while (opModeIsActive()) sleep(50);
    }

    private String tune() {
        Gains old = Gains.current();
        Gains keep = old;
        try {
            runFor(0.6, "Reading the battery");
            double restVolts = shooter.getVoltage();
            checkMotors();

            double slowest = min(Constants.shooterVelocities);
            double fastest = max(Constants.shooterVelocities);
            double middle = (slowest + fastest) / 2;
            Gains best = findRecovery(findFeedforward(slowest, fastest), middle);

            // Take turns so the battery draining is fair to both
            Result oldResult = new Result(), newResult = new Result();
            for (int i = 0; i < repeats; i++) {
                for (double speed : new double[]{slowest, middle, fastest}) {
                    test(old, speed, oldResult, "Final check: current gains");
                    test(best, speed, newResult, "Final check: new gains");
                }
            }
            note("FINAL current  " + old + "   " + oldResult);
            note("FINAL new      " + best + "   " + newResult);

            boolean better = newResult.score() < oldResult.score() - worthChanging && !newResult.unstable();
            if (better) keep = best;

            return "===== DONE: paste these over the same lines in Constants.java =====\n"
                    + keep.paste() + "\n\n"
                    + (better ? "NEW gains, they recover faster." : "Your current gains were already as good, so they are kept.")
                    + "\n  before: " + oldResult
                    + "\n  new:    " + newResult
                    + "\nThese are live until the robot restarts. Recheck a few shots before a match."
                    + (restVolts < lowBatteryVolts ? String.format(Locale.US,
                    "\nWARNING: the battery was only %.1f V. Charge it and run this again.", restVolts) : "");
        } catch (Aborted e) {
            keep = old;
            note("STOPPED: " + e.getMessage());
            return "===== STOPPED, gains not changed =====\n" + e.getMessage();
        } finally {
            keep.apply();
            shooter.setTestPower(Double.NaN, Double.NaN);
            shooter.setManualVelocity(Double.NaN);
            shooter.updateShooterState(ShooterSubsystem.ShooterState.OFF);
            robot.periodic();
            Scheduler.reset();
        }
    }

    /* -------------------------------------------- 1. MOTORS -------------------------------------------- */

    private void checkMotors() {
        double power = 0.3;
        shooter.setTestPower(power, 0);
        runFor(1.5, "Checking motor 1");
        double first = averageVelocity(0.2, "Checking motor 1");
        if (first < -60) throw new Aborted("The flywheel encoder reads backwards. Reverse the \"shooter\" motor and the other one with it.");
        if (first < 60) throw new Aborted("No flywheel speed. Check the \"shooter\" motor's power and encoder cables.");

        // On motor 2 alone the wheel should keep its speed. Dropping fast means it pushes the other way.
        shooter.setTestPower(0, power);
        runFor(1.5, "Checking motor 2");
        double second = averageVelocity(0.2, "Checking motor 2");
        if (second < 0.4 * first) throw new Aborted("The two flywheel motors push against each other. Flip shooter2's direction.");
        if (second < 0.9 * first) throw new Aborted("The \"shooter2\" motor isn't pushing. Check its power cable.");

        shooter.setTestPower(Double.NaN, Double.NaN);
    }

    /* -------------------------------------------- 2. F AND S -------------------------------------------- */

    private Gains findFeedforward(double slowest, double fastest) {
        // A rough F first: the speed 60% power settles at
        double power = 0.6;
        shooter.setTestPower(power, power);
        double before = 0, speed = averageVelocity(0.3, "Measuring top speed");
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < 8 && (timer.seconds() < 1 || speed > before * 1.005)) {
            before = speed;
            speed = averageVelocity(0.4, "Measuring top speed");
        }
        shooter.setTestPower(Double.NaN, Double.NaN);
        if (speed < 400) throw new Aborted("The flywheel is too slow at 60% power. Is something rubbing or jammed?");
        double roughF = at12Volts(power) / speed;

        // Then hold real speeds and fit power = S + F * velocity
        new Gains(roughF, 0, 4 * roughF, 0).apply();
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double target : new double[]{0.65 * slowest, 0.85 * slowest, (slowest + fastest) / 2, fastest}) {
            String doing = String.format(Locale.US, "Measuring the power for %.0f ticks/s", target);
            goTo(target, 8, doing);
            runFor(0.5, doing);
            ElapsedTime hold = new ElapsedTime();
            double v = 0, p = 0;
            int samples = 0;
            while (hold.seconds() < 1.2) {
                tick(doing);
                v += shooter.getVelocity();
                p += at12Volts(shooter.getPower());
                samples++;
            }
            v /= samples;
            p /= samples;
            note(String.format(Locale.US, "hold %.0f: %.0f ticks/s takes power %.3f at 12 V", target, v, p));
            if (p > 0.95) throw new Aborted(String.format(Locale.US,
                    "%.0f ticks/s takes nearly full power. Charge the battery or check for rubbing.", target));
            n++;
            sx += v;
            sy += p;
            sxx += v * v;
            sxy += v * p;
        }
        double f = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        double s = (sy - f * sx) / n;
        // Not believable: fall back to one straight line through zero
        if (!(f > 0) || s < 0 || s > 0.15) {
            s = 0;
            f = sxy / sxx;
        }
        return new Gains(f, s, 0, 0);
    }

    // ShooterSubsystem scales its output by 12 V / battery, so undo that to compare runs
    private double at12Volts(double power) {
        return power * shooter.getVoltage() / Constants.nominalVoltage;
    }

    /* -------------------------------------------- 3. P AND BANG-BANG -------------------------------------------- */

    private Gains findRecovery(Gains ff, double speed) {
        // P alone, from gentle to strong, until it starts to wobble
        List<Result> results = new ArrayList<>();
        for (double times : new double[]{3, 5, 8, 12, 18, 26}) {
            Result r = test(new Gains(ff.f, ff.s, times * ff.f, 0), speed, "Testing P");
            results.add(r);
            if (r.unstable()) break;
        }
        double p = pick(results).gains.p;

        // Then full power when far under. Widest (gentlest) first, so ties go to it.
        results.clear();
        for (double bang : new double[]{0, 100, 75, 50, 35, 25}) {
            results.add(test(new Gains(ff.f, ff.s, p, bang), speed, "Testing bang-bang threshold"));
        }
        double bang = pick(results).gains.bang;

        // P once more around the winner, now that full power does part of the work
        results.clear();
        for (double times : new double[]{0.6, 1, 1.5}) {
            results.add(test(new Gains(ff.f, ff.s, times * p, bang), speed, "Fine tuning P"));
        }
        return pick(results).gains;
    }

    // The best score, but an earlier (gentler) setting wins if it's practically as good
    private static Result pick(List<Result> results) {
        double best = Double.POSITIVE_INFINITY;
        for (Result r : results) best = Math.min(best, r.score());
        for (Result r : results) if (r.score() <= best + 0.02) return r;
        return results.get(0);
    }

    private Result test(Gains gains, double speed, String doing) {
        Result r = new Result();
        for (int i = 0; i < repeats; i++) test(gains, speed, r, doing);
        note(gains + "   " + r);
        return r;
    }

    // Drops the wheel by dipVelocity, then times how it comes back to speed
    private void test(Gains gains, double speed, Result result, String doing) {
        result.gains = gains;
        gains.apply();
        doing += "\n" + gains;
        goTo(speed - dipVelocity, 3, doing);
        shooter.setManualVelocity(speed);

        double window = 1.4, recoveredAt = window, top = 0, sum = 0, sumSquares = 0;
        int steady = 0;
        boolean inside = false, done = false;
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < window) {
            tick(doing);
            double t = timer.seconds(), error = speed - shooter.getVelocity();
            top = Math.max(top, -error);

            // Recovered = close to the target and still there 0.2 s later
            if (!done) {
                if (Math.abs(error) > recoveredWithin) {
                    inside = false;
                } else if (!inside) {
                    inside = true;
                    recoveredAt = t;
                } else if (t - recoveredAt > 0.2) {
                    done = true;
                }
            }
            if (t > window - 0.6) {
                sum += error;
                sumSquares += error * error;
                steady++;
            }
        }
        if (!done) recoveredAt = window;
        double mean = sum / Math.max(1, steady);
        double wobble = Math.sqrt(Math.max(0, sumSquares / Math.max(1, steady) - mean * mean));
        result.add(recoveredAt, top, wobble, mean);
    }

    /* -------------------------------------------- HELPERS -------------------------------------------- */

    // Waits until the wheel has been near the speed for a moment, or maxSec
    private void goTo(double speed, double maxSec, String doing) {
        shooter.updateShooterState(ShooterSubsystem.ShooterState.ON);
        shooter.setManualVelocity(speed);
        ElapsedTime timer = new ElapsedTime(), near = new ElapsedTime();
        while (timer.seconds() < maxSec && near.seconds() < 0.3) {
            tick(doing);
            if (Math.abs(shooter.getVelocity() - speed) > 40) near.reset();
        }
    }

    private void runFor(double sec, String doing) {
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < sec) tick(doing);
    }

    private double averageVelocity(double sec, String doing) {
        ElapsedTime timer = new ElapsedTime();
        double sum = 0;
        int n = 0;
        while (timer.seconds() < sec || n == 0) {
            tick(doing);
            sum += shooter.getVelocity();
            n++;
        }
        return sum / n;
    }

    // One robot loop, stopping everything if something is wrong
    private void tick(String doing) {
        if (!opModeIsActive()) throw new Aborted("STOP was pressed.");

        robot.periodic();
        robot.updateData();
        robot.data.log();

        dash.addLine("===== SHOOTER PIDF AUTO TUNER: RUNNING =====");
        dash.addLine(doing);
        dash.addData("Time", "%.0f s", runTimer.seconds());
        dash.addData("Target", shooter.getTargetVelocity());
        dash.addData("Velocity", shooter.getVelocity());
        dash.addData("Power", shooter.getPower());
        dash.update();

        double spareMs = loopMs - loopTimer.milliseconds();
        if (spareMs > 0) sleep((long) spareMs);
        loopTimer.reset();

        // A heavy wheel can't lose half its speed in one loop: that's the encoder cable cutting out
        double v = shooter.getVelocity();
        if (lastVelocity > 600 && v < 0.5 * lastVelocity && ++dropouts >= 3) {
            throw new Aborted("The flywheel encoder keeps cutting out, so the results would be wrong. Fix its cable.");
        }
        lastVelocity = v;
    }

    private void note(String line) {
        log.append(line).append('\n');
    }

    private static double min(double[] values) {
        double m = values[0];
        for (double v : values) m = Math.min(m, v);
        return m;
    }

    private static double max(double[] values) {
        double m = values[0];
        for (double v : values) m = Math.max(m, v);
        return m;
    }

}
