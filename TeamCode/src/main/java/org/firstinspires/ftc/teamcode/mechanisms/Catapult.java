package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.robots.CheckmateBot;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * THE catapult. The only class that sets catapult motor power in competition code. CheckmateBot creates
 * one (robot.catapult); Main TeleOp and all four autos use it; "Tune: Catapult AUTO" tunes it.
 *
 * How a shot works (a finite state machine, advanced by update() once per loop, never blocks):
 *   IDLE -> home()/load() -> HOMING / LOADING -> HOLDING (arm down against the rubber bands)
 *   fire():  [SEATING: short pull-down if the arm crept up] -> FIRING (full power up)
 *            -> the arm hits the top stop, or reaches RELEASE_ANGLE (then BRAKING pulse)
 *            -> COASTING (motors loose a moment) -> RETURNING (fast, then slow near the bottom) -> HOLDING
 *   ERROR on a jam / homing timeout;  MANUAL is for the tuner only.
 *
 * Units: arm angle in degrees UP from the loaded (bottom) position. Motor power is CheckmateBot's:
 * + pulls the arm down, - drives it up (fire).
 *
 * Tuning: the numbers below are defaults. "Tune: Catapult AUTO" saves /sdcard/FIRST/catapult_tune.txt,
 * and every Catapult loads it when it's created, so tuned values reach TeleOp and auto automatically.
 * UNTUNED (no file yet) = LEGACY_TIMED: exactly the old TestFinal shot (0.9 power for 0.25 s, hold 0.9),
 * but it reloads itself. So the robot is never worse than before tuning.
 *
 * History: written by the "FTC catapult code optimization" session (Dec 5). Merged in from the old
 * util/hardware/CatapultController (now deleted): fireCommand()/homeCommand() for the Ivy autos,
 * queueFire() (press fire early, it goes when ready), getReleaseCount(), and the untuned default above.
 */
public class Catapult {

    // ---------- constants (overwritten by catapult_tune.txt if present) ----------
    public static double TICKS_PER_DEG = 537.7 / 360.0;   // goBILDA 5203 312 RPM, at the output shaft
    public static double ARM_RADIUS_M = 0.229;            // pivot to far rod, Catapult v0.2 CAD
    public static double ENC_SIGN_L = 1, ENC_SIGN_R = 1;  // +1 = ticks rise when the arm goes down
    // TUNED Dec 6: right encoder read DEAD in the tuner (+3 ticks vs +8 left). Team decision: left encoder only.
    public static boolean USE_ENC_L = true, USE_ENC_R = false;

    public static double FIRE_POWER = 1.0;                // never voltage-scaled down
    public static boolean HAS_TOP_STOP = true;            // TUNED Dec 5: confirmed, the arm hits a hard stop
    // TUNED Dec 5 2026 ("Tune: Catapult AUTO" at 12.1 V): was 120 (a guess). Now 69.3, the measured hard stop.
    public static double TOP_ANGLE = 69.3;                // deg up from loaded; the ball leaves when the arm hits it
    public static double RELEASE_ANGLE = Double.NaN;      // TUNED Dec 5: not used (hard stop releases the ball)
    public static double BRAKE_PULSE_POWER = 1.0;         // reverse pulse to stop the arm at RELEASE_ANGLE
    public static double BRAKE_PULSE_TIME = 0.06;
    public static double STOP_VEL = 40;                   // deg/s: "arm hit the stop"
    // TUNED Dec 5: was 0.45. Now 0.25 s: the empty swing takes 145 ms; 0.25 is the tuner's floor.
    public static double FIRE_TIMEOUT = 0.25;             // s
    public static double COAST_TIME = 0.10;               // s, FLOAT after the shot before returning

    public static double SEAT_POWER = 0.6, SEAT_TIME = 0.06, HOME_TOL = 3;
    // TUNED Dec 5: HOLD_POWER was 0.6 (0.9 in the old TestFinal). Now 0.40, the lowest that holds the bands
    // down (+ margin). Motor current ~6.3 A total, battery ~2.5 A instead of ~15 A at 0.9.
    public static double HOLD_POWER = 0.40, HOLD_KP = 0.03;
    // ADDED Dec 6: extra power on top of HOLD_POWER while holding. HOLD_POWER is the tuner's "lowest that holds"
    // (measured at 12.1 V); with no margin the bands could win as the battery drops. Arm creeps up? raise this.
    public static double HOLD_MARGIN = 0.10;
    public static double HOME_POWER = 0.3, HOME_TIMEOUT = 2.5;
    // CHANGED Dec 6: RETURN_POWER 0.6 -> 0.8 (the fast part of the return, above RETURN_SLOW_ZONE degrees). Why: faster
    // reload between shots in teleop and auto. The last 15 deg still come down at the slow power so the arm doesn't
    // slam. If the arm bounces at the bottom, put this back to 0.6.
    public static double RETURN_POWER = 0.8, RETURN_SLOW_POWER = 0.25, RETURN_SLOW_ZONE = 15;
    public static double JAM_TIME = 0.08, JAM_MIN_DEG = 3;
    public static double STALL_AMPS = 8.0, STALL_TIME = 1.5;
    public static double MISMATCH_DEG = 5;

    // legacy behaviour for A/B testing (exactly what TestFinal does today)
    public static boolean LEGACY_TIMED = false;
    public static double LEGACY_POWER = 0.9, LEGACY_TIME = 0.25;

    // ---------- state ----------
    public enum State { IDLE, HOMING, LOADING, HOLDING, SEATING, FIRING, BRAKING, COASTING, RETURNING, ERROR, MANUAL }

    public static class Shot {
        public double vBefore, vMin = 99, peakDegPerSec, releaseDegPerSec, swingMs, startAngle, endAngle, maxAmps;
        public String end = "", mode = "";
        public double releaseSpeed() { return Math.toRadians(releaseDegPerSec) * ARM_RADIUS_M; }
    }

    private final CheckmateBot robot;
    private final DcMotorEx left, right;
    private State state = State.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private double homeL = 0, homeR = 0;
    private boolean homed = false;
    private double angle, vel, lastPower = 99, loopDt = 0.02;
    private DcMotor.ZeroPowerBehavior lastZpb = null;
    private int updates = 0, stopCount = 0;
    private boolean holdAfterReturn = true, stalling = false;
    public boolean mismatch = false;
    public String error = "";
    public Shot lastShot = null, current = null;
    /** set non-null to record {t_ms, angle, vel, power, volts} every update during a shot */
    public List<double[]> trace = null;
    private double lastVolts = 12;

    public Catapult(CheckmateBot robot) {
        this.robot = robot;
        this.left = robot.catapultLeft;
        this.right = robot.catapultRight;
        loadTune();
        zpb(DcMotor.ZeroPowerBehavior.BRAKE);
        rezero();
    }

    // ---------- commands ----------
    public void home() { holdAfterReturn = true; enter(State.HOMING); }
    public void load() { holdAfterReturn = true; enter(State.LOADING); }
    public void relax() { enter(State.IDLE); }

    /** Fire. If the arm isn't seated it pulses down first so every swing uses the full stroke. */
    public void fire() {
        if (isShooting()) return;
        current = new Shot();
        current.vBefore = readVolts();
        current.startAngle = angle;
        current.mode = LEGACY_TIMED ? "legacy" : (HAS_TOP_STOP ? "stop" : "angle");
        if (!LEGACY_TIMED && angle > HOME_TOL && angle < 25) enter(State.SEATING);
        else enter(State.FIRING);
    }

    public boolean isShooting() {
        return state == State.SEATING || state == State.FIRING || state == State.BRAKING || state == State.COASTING;
    }
    public boolean isReady() { return state == State.HOLDING && angle <= HOME_TOL + 2; }
    public boolean isBusy() { return state != State.HOLDING && state != State.IDLE && state != State.ERROR; }
    public State state() { return state; }
    public double angle() { return angle; }
    public double velocity() { return vel; }
    public boolean isHomed() { return homed; }

    // ---------- queued fire + Ivy commands (merged from CatapultController) ----------
    private boolean firePending = false;
    private int releaseCount = 0;

    /** Fire now if ready, otherwise the moment the arm is back down and holding. */
    public void queueFire() { firePending = true; }
    public void cancelQueuedFire() { firePending = false; }
    public boolean isFireQueued() { return firePending; }
    /** Goes up by one each time a shot is released. */
    public int getReleaseCount() { return releaseCount; }
    /**
     * True while the catapult motors pull big current (homing, seating, firing, braking, returning).
     * CheckmateBot pauses the intake during these so the two peaks never stack on the battery.
     */
    public boolean isHighCurrent() {
        switch (state) {
            case HOMING: case LOADING: case SEATING: case FIRING: case BRAKING: case RETURNING: return true;
            default: return false;
        }
    }

    /** "LEGACY" (untuned, timed shot) or "ENCODER" (tuned release). */
    public static String modeName() { return LEGACY_TIMED ? "LEGACY (untuned)" : "ENCODER (tuned)"; }

    /**
     * Auto: one shot. Waits for the arm to be ready, fires, and FINISHES WHEN THE BALL IS RELEASED, so
     * the next path starts while the arm is still coming back down. Requires this catapult, so two
     * shots can never overlap. Also ends on ERROR/IDLE so an auto can't get stuck here.
     */
    public Command fireCommand() {
        final int[] target = new int[1];
        return Command.build()
                .setStart(() -> { target[0] = releaseCount + 1; queueFire(); })
                .setDone(() -> releaseCount >= target[0] || state == State.ERROR || state == State.IDLE)
                .setEnd(end -> cancelQueuedFire())
                .requiring(this);
    }

    /** Auto: home the arm (drive down into the bottom and zero). Ends when holding, or on ERROR. */
    public Command homeCommand() {
        return Command.build()
                .setStart(this::home)
                .setDone(() -> state == State.HOLDING || state == State.ERROR)
                .requiring(this);
    }

    // ---------- loop ----------
    public void update() {
        if (firePending && isReady()) { firePending = false; fire(); }
        loopDt = Range.clip(loopTimer.seconds(), 0.001, 0.1);
        loopTimer.reset();
        updates++;
        read();
        double t = stateTimer.seconds();

        if (state == State.IDLE) {
            zpb(DcMotor.ZeroPowerBehavior.BRAKE);
            power(0);

        } else if (state == State.HOMING) {
            power(Math.max(HOME_POWER, HOLD_POWER + HOLD_MARGIN + 0.15));   // must beat the bands (CHANGED Dec 6: + margin)
            if (t > 0.15 && Math.abs(vel) < 5) { if (stopCount++ > 5) { rezero(); homed = true; enter(State.HOLDING); } }
            else stopCount = 0;
            if (t > HOME_TIMEOUT) fail("homing timed out (arm not reaching a stop)");

        } else if (state == State.LOADING || state == State.RETURNING) {
            double fast = Math.max(RETURN_POWER, HOLD_POWER + 0.2), slow = Math.max(RETURN_SLOW_POWER, HOLD_POWER + 0.1);
            power(angle > RETURN_SLOW_ZONE ? fast : slow);
            if (angle <= HOME_TOL || (t > 0.2 && angle < 8 && Math.abs(vel) < 5)) enter(holdAfterReturn ? State.HOLDING : State.IDLE);
            if (t > 1.5) enter(State.HOLDING);

        } else if (state == State.HOLDING) {
            zpb(DcMotor.ZeroPowerBehavior.BRAKE);
            power(Range.clip(HOLD_POWER + HOLD_MARGIN + Math.max(0, angle) * HOLD_KP, 0, 1));
            // FIXED Dec 6: was "re-zero whenever the arm sits still within 0.3-1.5 deg of zero". If the hold power
            // couldn't quite beat the bands, the arm crept up ~1 deg, sat still, got re-zeroed THERE, crept up again,
            // and so on: the "bottom" ratcheted upward and the arm stopped going all the way down. Now the zero can
            // only move DOWN (arm is lower than we thought = real encoder drift), never up.
            if (t > 0.3 && Math.abs(vel) < 3 && angle < -0.3 && angle > -1.5) rezero();
            if (updates % 8 == 0) checkStall();

        } else if (state == State.SEATING) {
            power(SEAT_POWER);
            if (t >= SEAT_TIME) enter(State.FIRING);

        } else if (state == State.FIRING) {
            zpb(DcMotor.ZeroPowerBehavior.FLOAT);
            if (LEGACY_TIMED) {
                power(-LEGACY_POWER);
                track(t);
                if (t >= LEGACY_TIME) { zpb(DcMotor.ZeroPowerBehavior.BRAKE); endShot("timer", State.COASTING); }
            } else {
                power(-FIRE_POWER);
                track(t);
                double predicted = angle + vel * loopDt * 0.5;   // don't release a loop late
                if (t > JAM_TIME && angle < current.startAngle + JAM_MIN_DEG) { fail("jam: arm didn't move on fire"); }
                else if (!HAS_TOP_STOP && !Double.isNaN(RELEASE_ANGLE) && predicted >= RELEASE_ANGLE) endShot("angle", State.BRAKING);
                else if (angle >= TOP_ANGLE + 10) endShot("limit", State.BRAKING);
                else if (angle > 20 && vel < STOP_VEL) { if (++stopCount >= 2) endShot("stop", State.COASTING); }
                else if (t > FIRE_TIMEOUT) endShot("timeout", State.COASTING);
                else stopCount = 0;
            }

        } else if (state == State.BRAKING) {
            zpb(DcMotor.ZeroPowerBehavior.BRAKE);
            power(BRAKE_PULSE_POWER);
            track(t);
            if (t >= BRAKE_PULSE_TIME || vel < 0) enter(State.COASTING);

        } else if (state == State.COASTING) {
            if (!LEGACY_TIMED) zpb(DcMotor.ZeroPowerBehavior.FLOAT);
            power(0);
            track(t);
            if (t >= (LEGACY_TIMED ? 0.3 : COAST_TIME)) {
                if (current != null) { lastShot = current; current = null; }
                zpb(DcMotor.ZeroPowerBehavior.BRAKE);
                enter(State.RETURNING);
            }

        } else if (state == State.MANUAL) {
            // tuner drives the motors directly through rawPower(); only read here

        } else if (state == State.ERROR) {
            zpb(DcMotor.ZeroPowerBehavior.BRAKE);
            power(0);
        }
    }

    // ---------- internals ----------
    private void read() {
        double aL = ENC_SIGN_L * (homeL - left.getCurrentPosition()) / TICKS_PER_DEG;
        double aR = ENC_SIGN_R * (homeR - right.getCurrentPosition()) / TICKS_PER_DEG;
        double vL = -ENC_SIGN_L * left.getVelocity() / TICKS_PER_DEG;
        double vR = -ENC_SIGN_R * right.getVelocity() / TICKS_PER_DEG;
        if (USE_ENC_L && USE_ENC_R) {
            angle = (aL + aR) / 2; vel = (vL + vR) / 2;
            mismatch = Math.abs(aL - aR) > MISMATCH_DEG;
        } else if (USE_ENC_L) { angle = aL; vel = vL; }
        else { angle = aR; vel = vR; }
    }

    private void track(double t) {
        if (current == null) return;
        if (state == State.FIRING && updates % 4 == 0) current.vMin = Math.min(current.vMin, readVolts());
        current.peakDegPerSec = Math.max(current.peakDegPerSec, vel);
        if (trace != null) trace.add(new double[]{elapsed.milliseconds(), angle, vel, lastPower, lastVolts});
    }
    private final ElapsedTime elapsed = new ElapsedTime();
    public void resetTraceClock() { elapsed.reset(); }

    private void endShot(String why, State next) {
        releaseCount++;                       // the ball has left: autos can drive away now
        if (current != null) {
            current.end = why;
            current.swingMs = stateTimer.milliseconds();
            current.endAngle = angle;
            // with a top stop the ball leaves at impact, so the peak speed is the launch speed
            current.releaseDegPerSec = why.equals("angle") ? vel : current.peakDegPerSec;
        }
        stopCount = 0;
        enter(next);
    }

    private void checkStall() {
        double amps = left.getCurrent(CurrentUnit.AMPS) + right.getCurrent(CurrentUnit.AMPS);
        if (current != null) current.maxAmps = Math.max(current.maxAmps, amps);
        if (amps / 2 > STALL_AMPS) {
            if (!stalling) { stalling = true; stallTimer.reset(); }
            if (stallTimer.seconds() > STALL_TIME) { HOLD_POWER = Math.max(0.2, HOLD_POWER - 0.1); error = "stall: hold power lowered"; stalling = false; }
        } else stalling = false;
    }

    public double readVolts() {
        double v = robot.controlHubVoltageSensor.getVoltage();
        if (v > 0) lastVolts = v;
        return lastVolts;
    }

    private void fail(String why) { error = why; enter(State.ERROR); }

    private void enter(State s) { state = s; stateTimer.reset(); stopCount = 0; if (s == State.FIRING || s == State.SEATING) elapsed.reset(); }

    private void power(double p) {
        if (p == lastPower) return;          // each write is a hub transaction
        lastPower = p;
        left.setPower(p);
        right.setPower(p);
    }

    private void zpb(DcMotor.ZeroPowerBehavior b) {
        if (b == lastZpb) return;
        lastZpb = b;
        left.setZeroPowerBehavior(b);
        right.setZeroPowerBehavior(b);
    }

    public void rezero() {
        homeL = left.getCurrentPosition();
        homeR = right.getCurrentPosition();
        angle = 0;
    }

    /** raw access for the tuner only */
    public void rawPower(double p) { power(p); }
    public void rawZpb(DcMotor.ZeroPowerBehavior b) { zpb(b); }
    public void forceState(State s) { enter(s); }
    public void markHomed() { rezero(); homed = true; }

    public String status() {
        return String.format(Locale.US, "%s  %.1f°  %.0f°/s%s%s", state, angle, vel,
                mismatch ? "  ENCODER MISMATCH" : "", error.isEmpty() ? "" : "  [" + error + "]");
    }

    // ---------- tune file ----------
    public static File tuneFile() { return new File(AppUtil.FIRST_FOLDER, "catapult_tune.txt"); }

    public static void loadTune() {
        File f = tuneFile();
        // no tune file yet = untuned robot: behave exactly like the old TestFinal shot (see header)
        // CHANGED Dec 5: the untimed fallback held at 0.9 (TestFinal). The tune proved 0.40 holds, so the
        // fallback holds at 0.45 (a little margin, since this mode has no encoder correction).
        if (!f.exists()) { LEGACY_TIMED = true; HOLD_POWER = 0.45; return; }
        LEGACY_TIMED = false;
        try (BufferedReader r = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = r.readLine()) != null) {
                String[] kv = line.split("=");
                if (kv.length != 2) continue;
                String k = kv[0].trim();
                String v = kv[1].trim();
                if (k.equals("ENC_SIGN_L")) ENC_SIGN_L = Double.parseDouble(v);
                else if (k.equals("ENC_SIGN_R")) ENC_SIGN_R = Double.parseDouble(v);
                else if (k.equals("USE_ENC_L")) USE_ENC_L = Boolean.parseBoolean(v);
                else if (k.equals("USE_ENC_R")) USE_ENC_R = Boolean.parseBoolean(v);
                else if (k.equals("HAS_TOP_STOP")) HAS_TOP_STOP = Boolean.parseBoolean(v);
                else if (k.equals("TOP_ANGLE")) TOP_ANGLE = Double.parseDouble(v);
                else if (k.equals("RELEASE_ANGLE")) RELEASE_ANGLE = Double.parseDouble(v);
                else if (k.equals("HOLD_POWER")) HOLD_POWER = Double.parseDouble(v);
                else if (k.equals("FIRE_TIMEOUT")) FIRE_TIMEOUT = Double.parseDouble(v);
                else if (k.equals("STOP_VEL")) STOP_VEL = Double.parseDouble(v);
                else if (k.equals("SWEET_MIN")) SWEET_MIN = Double.parseDouble(v);
                else if (k.equals("SWEET_MAX")) SWEET_MAX = Double.parseDouble(v);
                else if (k.equals("SWEET_VOLTS")) SWEET_VOLTS = Double.parseDouble(v);
                else if (k.equals("SPEED_A")) SPEED_A = Double.parseDouble(v);
                else if (k.equals("SPEED_B")) SPEED_B = Double.parseDouble(v);
                // CHANGED Dec 6: BALLS_PER_SHOT is no longer read from the tune file. Was: the file's 3 overrode the code.
                // Now: the code value (4) always wins. Why: the tuner only compares 2 vs 3, so it always saves 3, but the
                // team confirmed the cup launches all 4 together.
            }
        } catch (Exception ignored) { }
    }

    public static boolean saveTune(List<String> extraLines) {
        List<String> L = new ArrayList<>();
        L.add("ENC_SIGN_L=" + ENC_SIGN_L);
        L.add("ENC_SIGN_R=" + ENC_SIGN_R);
        L.add("USE_ENC_L=" + USE_ENC_L);
        L.add("USE_ENC_R=" + USE_ENC_R);
        L.add("HAS_TOP_STOP=" + HAS_TOP_STOP);
        L.add("TOP_ANGLE=" + TOP_ANGLE);
        L.add("RELEASE_ANGLE=" + RELEASE_ANGLE);
        L.add("HOLD_POWER=" + HOLD_POWER);
        L.add("FIRE_TIMEOUT=" + FIRE_TIMEOUT);
        L.add("STOP_VEL=" + STOP_VEL);
        L.add("SWEET_MIN=" + SWEET_MIN);
        L.add("SWEET_MAX=" + SWEET_MAX);
        L.add("SWEET_VOLTS=" + SWEET_VOLTS);
        L.add("SPEED_A=" + SPEED_A);
        L.add("SPEED_B=" + SPEED_B);
        L.add("BALLS_PER_SHOT=" + BALLS_PER_SHOT);
        if (extraLines != null) L.addAll(extraLines);
        try (FileWriter w = new FileWriter(tuneFile())) {
            for (String s : L) w.write(s + "\n");
            return true;
        } catch (Exception e) { return false; }
    }

    // ---------- aiming help (filled by the tuner's distance sweep) ----------
    // TUNED Dec 6 (distance sweep at 12.67 V): balls go in from 11-23 in, catapult pivot to the hive base along
    // the floor. Aim for the middle (~17 in). Speed changes only 0.08 m/s per volt, so battery level barely matters.
    public static double SWEET_MIN = 11, SWEET_MAX = 23, SWEET_VOLTS = 12.67;
    public static double SPEED_A = Double.NaN, SPEED_B = Double.NaN;   // release speed (m/s) = A * volts + B
    // CHANGED Dec 6: was 3 (from the Dec 5 tune, which only tested 2 vs 3). Now 4. Why: the team confirmed the
    // catapult launches all 4 balls at once. With 4, no preload is left after the first shot, so the NO FLOWER
    // autos skip the leftover-ball trip to the top cell (the blue S1_TO_S2 path) and go straight to the GARDEN.
    public static int BALLS_PER_SHOT = 4;

    /**
     * Sweet-spot distance band corrected for battery voltage. Range scales with speed squared,
     * so a tired battery pulls the band closer. Returns {min, max} in inches, or NaNs if untuned.
     */
    public static double[] sweetSpot(double volts) {
        if (Double.isNaN(SWEET_MIN)) return new double[]{Double.NaN, Double.NaN};
        double k = 1;
        if (!Double.isNaN(SPEED_A)) {
            double vNow = SPEED_A * volts + SPEED_B, vRef = SPEED_A * SWEET_VOLTS + SPEED_B;
            if (vRef > 0.5 && vNow > 0.5) k = (vNow * vNow) / (vRef * vRef);
        }
        return new double[]{SWEET_MIN * k, SWEET_MAX * k};
    }
}
