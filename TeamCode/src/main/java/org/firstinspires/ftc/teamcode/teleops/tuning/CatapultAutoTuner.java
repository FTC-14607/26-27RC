package org.firstinspires.ftc.teamcode.teleops.tuning;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.mechanisms.Catapult;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robots.CheckmateBot;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Guided catapult tuner. gamepad1 only. A = go / yes, B = skip stage.
 *
 * The robot measures everything it can by itself (encoders, swing range, hold power, shot speed,
 * timer vs new release). It can't see where balls land, so for loaded shots a person marks each
 * result with one button. Results go to /sdcard/FIRST/catapult_tune.txt, which Catapult loads
 * automatically, plus catapult_shots.csv and catapult_samples.csv for deeper analysis.
 */
@TeleOp(name = "Tune: Catapult AUTO", group = "Tuning")
public class CatapultAutoTuner extends LinearOpMode {

    private CheckmateBot robot;
    private Catapult cat;
    private List<LynxModule> hubs;
    private Follower follower = null;
    private boolean followerActive = false;

    private static class Rec {
        int n, balls; String kind, result = ""; double dist = Double.NaN; Catapult.Shot s; boolean cutShort;
    }
    private final List<Rec> recs = new ArrayList<>();
    private final List<String> samples = new ArrayList<>();
    private final List<String> report = new ArrayList<>();
    private int shotCount = 0;
    private String lastMsg = "";

    // gamepad edges
    private boolean pA, pB, pX, pY, pUp, pDown, pLB, pRB;
    private boolean eA, eB, eX, eY, eUp, eDown, eLB, eRB;

    @Override
    public void runOpMode() {
        robot = new CheckmateBot(this);
        robot.showTelemetry = false;
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        cat = new Catapult(robot);
        // the tuner always tests the encoder release (its A/B stage switches LEGACY_TIMED itself)
        Catapult.LEGACY_TIMED = false;

        telemetry.addLine("CATAPULT AUTO TUNER");
        telemetry.addLine("Fresh, fully charged battery. Arm area clear. Cup EMPTY.");
        telemetry.addLine("Robot flat on the floor with room to back up ~4 ft (last stage).");
        telemetry.addLine("A = go/yes   B = skip stage");
        telemetry.update();
        waitForStart();

        stageEncoders();
        stageHome();
        stageSwingRange();
        stageHoldPower();
        stageEmptyShots();
        stageLoadedShots();
        if (!Catapult.HAS_TOP_STOP) stageReleaseAngle();
        stageDistanceSweep();
        finish();
    }

    // =====================================================================================
    // Stage 1: encoder direction and health
    // =====================================================================================
    private void stageEncoders() {
        if (!ask("1/8  ENCODER CHECK", "Arm moves a little up, then down.", "Cup empty.")) return;
        cat.forceState(Catapult.State.MANUAL);
        cat.rawZpb(DcMotor.ZeroPowerBehavior.BRAKE);
        bulk();
        int l0 = robot.catapultLeft.getCurrentPosition(), r0 = robot.catapultRight.getCurrentPosition();
        cat.rawPower(-0.25); hold(0.15);                     // up
        cat.rawPower(0); hold(0.1);
        bulk();
        int l1 = robot.catapultLeft.getCurrentPosition(), r1 = robot.catapultRight.getCurrentPosition();
        cat.rawPower(0.6); hold(0.2);                        // down (must beat the bands)
        cat.rawPower(0); hold(0.1);
        bulk();
        int l2 = robot.catapultLeft.getCurrentPosition(), r2 = robot.catapultRight.getCurrentPosition();

        // "down" ticks: the down move, or the opposite of the up move, whichever moved more
        double dL = Math.abs(l2 - l1) >= Math.abs(l1 - l0) ? (l2 - l1) : -(l1 - l0);
        double dR = Math.abs(r2 - r1) >= Math.abs(r1 - r0) ? (r2 - r1) : -(r1 - r0);
        boolean deadL = Math.abs(dL) < 4, deadR = Math.abs(dR) < 4;
        if (deadL && deadR) {
            show("ENCODER CHECK FAILED", "Neither encoder moved. Arm jammed, motors unplugged,",
                    "or encoder cables loose. Fix and restart. Press A to continue anyway.");
            waitA();
            return;
        }
        Catapult.USE_ENC_L = !deadL;
        Catapult.USE_ENC_R = !deadR;
        if (!deadL) Catapult.ENC_SIGN_L = Math.signum(dL);
        if (!deadR) Catapult.ENC_SIGN_R = Math.signum(dR);
        String msg = String.format(Locale.US, "L %s (%+.0f ticks)  R %s (%+.0f ticks)",
                deadL ? "DEAD" : "ok", dL, deadR ? "DEAD" : "ok", dR);
        report.add("Encoders: " + msg);
        if (!deadL && !deadR && Math.abs(Math.abs(dL) - Math.abs(dR)) > 0.25 * Math.max(Math.abs(dL), Math.abs(dR)))
            report.add("WARNING: left/right moved different amounts -> check Sonic Hub set screws");
        cat.relax();
    }

    // =====================================================================================
    // Stage 2: home
    // =====================================================================================
    private void stageHome() {
        cat.home();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && cat.state() == Catapult.State.HOMING && t.seconds() < 4) spin("2/8  HOMING", "Pulling arm down to its stop...");
        if (cat.state() == Catapult.State.ERROR) {
            report.add("Homing failed: " + cat.error);
            show("HOMING FAILED", cat.error, "Press A to continue (angles may be off).");
            waitA();
            cat.markHomed();
            cat.load();
        } else report.add("Homed OK");
    }

    // =====================================================================================
    // Stage 3: swing range and whether there's a hard stop at the top
    // =====================================================================================
    private void stageSwingRange() {
        if (!ask("3/8  SWING RANGE", "Arm rises SLOWLY (power -0.25) until it stops.", "Cup empty. Hands clear.")) return;
        cat.forceState(Catapult.State.MANUAL);
        cat.rawZpb(DcMotor.ZeroPowerBehavior.BRAKE);
        double top = measureTop(-0.25);
        double top2 = Double.NaN;
        boolean stopped = top < 170;
        if (stopped) {
            top2 = measureTop(-0.4);                  // push harder: a hard stop won't move
            stopped = Math.abs(top2 - top) < 4 && top2 < 170;
        }
        cat.rawPower(0);
        Catapult.HAS_TOP_STOP = stopped;
        Catapult.TOP_ANGLE = Double.isNaN(top2) ? top : Math.max(top, top2);
        report.add(String.format(Locale.US, "Swing: top %.1f deg, %s", Catapult.TOP_ANGLE,
                stopped ? "HARD STOP found (ball leaves at impact)" : "NO hard stop (release by angle + brake)"));
        cat.load();
        waitReady(3);
    }

    private double measureTop(double p) {
        cat.rawPower(p);
        ElapsedTime t = new ElapsedTime();
        double maxA = -999;
        int still = 0;
        while (opModeIsActive() && t.seconds() < 2.5) {
            bulk(); cat.update();
            maxA = Math.max(maxA, cat.angle());
            if (t.seconds() > 0.25 && Math.abs(cat.velocity()) < 5) still++; else still = 0;
            if (still > 15) break;
            if (cat.angle() > 170) break;
        }
        return maxA;
    }

    // =====================================================================================
    // Stage 4: minimum hold power against the bands
    // =====================================================================================
    private void stageHoldPower() {
        if (!ask("4/8  HOLD POWER", "Arm held down while power steps down", "until the bands start lifting it.")) return;
        cat.load();
        waitReady(3);
        cat.forceState(Catapult.State.MANUAL);
        cat.rawZpb(DcMotor.ZeroPowerBehavior.BRAKE);
        double p = 0.9, found = Double.NaN, ampsAt = 0;
        while (opModeIsActive() && p >= 0.05) {
            cat.rawPower(p);
            ElapsedTime t = new ElapsedTime();
            boolean lifted = false;
            while (opModeIsActive() && t.seconds() < 0.35) {
                bulk(); cat.update();
                if (cat.angle() > 2.0) { lifted = true; break; }
            }
            if (lifted) { found = p + 0.05; break; }
            ampsAt = robot.catapultLeft.getCurrent(CurrentUnit.AMPS) + robot.catapultRight.getCurrent(CurrentUnit.AMPS);
            p -= 0.05;
        }
        if (Double.isNaN(found)) found = 0.1;
        Catapult.HOLD_POWER = Range.clip(found + 0.05, 0.15, 0.9);
        report.add(String.format(Locale.US, "Hold power: %.2f (was 0.90). Holding current about %.1f A total at the last stable step",
                Catapult.HOLD_POWER, ampsAt));
        cat.load();
        waitReady(3);
    }

    // =====================================================================================
    // Stage 5: empty shots, new release vs today's timer (alternating to cancel battery drift)
    // =====================================================================================
    private void stageEmptyShots() {
        if (!ask("5/8  EMPTY SHOTS (4)", "Alternates NEW release and TODAY's 0.9/0.25s timer.",
                "Cup EMPTY. Each shot waits for A.")) return;
        List<Double> newV = new ArrayList<>(), oldV = new ArrayList<>(), newMs = new ArrayList<>(), oldEndAngle = new ArrayList<>();
        int cut = 0;
        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            boolean legacy = (i % 2 == 1);
            if (!ask("Empty shot " + (i + 1) + "/4: " + (legacy ? "TODAY (timer)" : "NEW release"), "A = fire, B = stop this stage")) break;
            Rec r = shoot(legacy ? "empty-legacy" : "empty-new", 0, Double.NaN, legacy);
            if (r == null) break;
            if (legacy) {
                oldV.add(r.s.releaseSpeed());
                oldEndAngle.add(r.s.endAngle);
                if (r.cutShort) cut++;
            } else { newV.add(r.s.releaseSpeed()); newMs.add(r.s.swingMs); }
        }
        if (!newMs.isEmpty()) Catapult.FIRE_TIMEOUT = Range.clip(max(newMs) * 1.6 / 1000.0, 0.25, 0.6);
        if (!Catapult.HAS_TOP_STOP && Double.isNaN(Catapult.RELEASE_ANGLE) && !oldEndAngle.isEmpty())
            Catapult.RELEASE_ANGLE = mean(oldEndAngle);   // start from today's effective launch angle
        report.add(String.format(Locale.US, "Empty: NEW %.2f m/s vs TODAY %.2f m/s (%+.0f%%). Swing %.0f ms. Timer cut swing short in %d/%d",
                mean(newV), mean(oldV), 100 * (mean(newV) / mean(oldV) - 1), mean(newMs), cut, oldV.size()));
    }

    // =====================================================================================
    // Stage 6: loaded shots, 3 balls vs 2 balls, person marks each result
    // =====================================================================================
    private void stageLoadedShots() {
        if (!ask("6/8  LOADED SHOTS", "Robot at your normal shooting spot.", "3x three-ball shots, then 3x two-ball shots.",
                "After each shot mark the result.")) return;
        double[] score = new double[4];
        int[] n = new int[4];
        for (int balls = 3; balls >= 2 && opModeIsActive(); balls--) {
            for (int i = 0; i < 3 && opModeIsActive(); i++) {
                rehome();   // ADDED Dec 6: arm firmly down + re-zeroed before every load (see rehome())
                if (!ask("Load " + balls + " balls (shot " + (i + 1) + "/3)", "A = fire, B = skip")) break;
                Rec r = shoot("loaded", balls, Double.NaN, false);
                if (r == null) break;
                r.result = mark();
                if (!r.result.equals("NOCOUNT")) { n[balls]++; if (r.result.equals("IN")) score[balls]++; }
            }
        }
        double rate3 = n[3] > 0 ? score[3] / n[3] : 0, rate2 = n[2] > 0 ? score[2] / n[2] : 0;
        Catapult.BALLS_PER_SHOT = (rate2 * 2 > rate3 * 3) ? 2 : 3;
        report.add(String.format(Locale.US, "3 balls: %.2f m/s, in %d/%d | 2 balls: %.2f m/s, in %d/%d -> use %d per shot",
                meanSpeed("loaded", 3), (int) score[3], n[3], meanSpeed("loaded", 2), (int) score[2], n[2], Catapult.BALLS_PER_SHOT));
    }

    // =====================================================================================
    // Stage 7: release angle (only when there's no hard stop)
    // =====================================================================================
    private void stageReleaseAngle() {
        if (Double.isNaN(Catapult.RELEASE_ANGLE)) Catapult.RELEASE_ANGLE = Catapult.TOP_ANGLE - 10;
        if (!ask("7/8  RELEASE ANGLE", String.format(Locale.US, "Tries %.0f, %.0f, %.0f deg, 2 shots each.",
                Catapult.RELEASE_ANGLE - 12, Catapult.RELEASE_ANGLE, Catapult.RELEASE_ANGLE + 12), "Same shooting spot.")) return;
        double base = Catapult.RELEASE_ANGLE, best = base, bestRate = -1;
        double[] tries = {base - 12, base, base + 12};
        for (double a : tries) {
            if (a >= Catapult.TOP_ANGLE + 5 || a < 30) continue;
            Catapult.RELEASE_ANGLE = a;
            int in = 0, cnt = 0;
            for (int i = 0; i < 2 && opModeIsActive(); i++) {
                rehome();   // ADDED Dec 6: arm firmly down + re-zeroed before every load (see rehome())
                if (!ask(String.format(Locale.US, "Angle %.0f: load %d balls", a, Catapult.BALLS_PER_SHOT), "A = fire, B = skip")) break;
                Rec r = shoot("angle" + (int) a, Catapult.BALLS_PER_SHOT, Double.NaN, false);
                if (r == null) break;
                r.result = mark();
                if (!r.result.equals("NOCOUNT")) { cnt++; if (r.result.equals("IN")) in++; }
            }
            double rate = cnt > 0 ? (double) in / cnt : 0;
            if (rate > bestRate || (rate == bestRate && a == base)) { bestRate = rate; best = a; }
        }
        Catapult.RELEASE_ANGLE = best;
        report.add(String.format(Locale.US, "Release angle: %.0f deg", best));
    }

    // =====================================================================================
    // Stage 8: distance sweep. Pedro moves the robot back 3 in per step; person marks each shot.
    // =====================================================================================
    private static final double STEP_IN = 3.0;

    private void stageDistanceSweep() {
        if (!ask("8/8  SWEET-SPOT DISTANCE", "Robot backs away 3 in per shot using odometry.",
                "Start at the CLOSEST spot you'd ever shoot from, aimed at the up cell.")) return;
        double startDist = 24;
        int sign = -1;   // -1 = robot moves backward (front faces the hive)
        while (opModeIsActive()) {
            edges();
            if (eUp) startDist += 1; if (eDown) startDist -= 1;
            if (eRB) startDist += 6; if (eLB) startDist -= 6;
            if (eX) sign = -sign;
            if (eA) break;
            if (eB) return;
            bulk(); cat.update();
            telemetry.addLine("Tape-measure: catapult PIVOT to the hive base, floor distance");
            telemetry.addData("Start distance", "%.0f in  (dpad ±1, bumpers ±6)", startDist);
            telemetry.addData("Each step moves robot", "%s  (X to flip)", sign < 0 ? "BACKWARD" : "FORWARD");
            telemetry.addLine("A = start, B = skip");
            telemetry.update();
        }
        if (follower == null) follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        followerActive = true;
        int longsInARow = 0;
        for (int k = 0; k < 12 && opModeIsActive(); k++) {
            Pose target = new Pose(sign * k * STEP_IN, 0, 0);
            follower.hold(target);
            ElapsedTime t = new ElapsedTime();
            while (opModeIsActive() && t.seconds() < 3.0) {
                spin("Moving to step " + k, String.format(Locale.US, "%.0f in from hive", startDist + k * STEP_IN));
                Pose p = follower.pose();
                if (t.seconds() > 0.5 && Math.hypot(p.x() - target.x(), p.y() - target.y()) < 0.75) break;
            }
            double dist = startDist + k * STEP_IN;
            rehome();   // ADDED Dec 6: arm firmly down + re-zeroed before every load (see rehome())
            if (!ask(String.format(Locale.US, "%.0f in: load %d balls", dist, Catapult.BALLS_PER_SHOT), "A = fire, B = end sweep")) break;
            followerActive = false;               // stop driving during the shot (power budget)
            robot.drive(0, 0, 0);
            Rec r = shoot("sweep", Catapult.BALLS_PER_SHOT, dist, false);
            followerActive = true;
            if (r == null) break;
            r.result = mark();
            if (r.result.equals("LONG")) { if (++longsInARow >= 2) break; } else longsInARow = 0;
        }
        followerActive = false;
        robot.drive(0, 0, 0);

        double lo = Double.NaN, hi = Double.NaN; List<Double> volts = new ArrayList<>();
        for (Rec r : recs) {
            if (!r.kind.equals("sweep")) continue;
            volts.add(r.s.vBefore);
            if (!r.result.equals("IN")) continue;
            lo = Double.isNaN(lo) ? r.dist : Math.min(lo, r.dist);
            hi = Double.isNaN(hi) ? r.dist : Math.max(hi, r.dist);
        }
        if (!Double.isNaN(lo)) {
            if (hi - lo < 1) { lo -= 1.5; hi += 1.5; }
            Catapult.SWEET_MIN = lo; Catapult.SWEET_MAX = hi; Catapult.SWEET_VOLTS = mean(volts);
            report.add(String.format(Locale.US, "Sweet spot: %.0f-%.0f in at %.2f V", lo, hi, Catapult.SWEET_VOLTS));
        } else report.add("Sweet spot: no shots marked IN");
    }

    // =====================================================================================
    // Shooting with the fast loop
    // =====================================================================================
    private Rec shoot(String kind, int balls, double dist, boolean legacy) {
        if (!cat.isReady()) { cat.load(); waitReady(3); }
        Catapult.LEGACY_TIMED = legacy;
        List<double[]> tr = new ArrayList<>();
        cat.trace = tr;
        cat.lastShot = null;
        cat.fire();
        // shot mode: one bulk read + catapult only, no telemetry, no IMU, no Pinpoint
        ElapsedTime t = new ElapsedTime();
        int loops = 0;
        while (opModeIsActive() && cat.isShooting() && t.seconds() < 1.5) { bulk(); cat.update(); loops++; }
        double loopMs = loops > 0 ? t.milliseconds() / loops : 0;
        cat.trace = null;
        Catapult.LEGACY_TIMED = false;
        if (cat.state() == Catapult.State.ERROR || cat.lastShot == null) {
            report.add("Shot aborted: " + cat.error);
            show("SHOT ABORTED", cat.error, "Press A to continue.");
            waitA();
            cat.error = "";
            cat.load();
            waitReady(3);
            return null;
        }
        Rec r = new Rec();
        r.n = ++shotCount; r.kind = kind; r.balls = balls; r.dist = dist; r.s = cat.lastShot;
        if (legacy && !tr.isEmpty()) {
            double[] last = tr.get(tr.size() - 1);
            for (double[] row : tr) if (row[0] <= Catapult.LEGACY_TIME * 1000) last = row;
            r.cutShort = last[2] > Catapult.STOP_VEL * 2 && last[1] < Catapult.TOP_ANGLE - 5;
        }
        for (double[] row : tr)
            samples.add(String.format(Locale.US, "%d,%s,%.1f,%.2f,%.1f,%.2f,%.2f", r.n, kind, row[0], row[1], row[2], row[3], row[4]));
        recs.add(r);
        waitReady(2);
        lastMsg = String.format(Locale.US, "shot %d %.2f m/s, end=%s, swing %.0fms, V %.2f->%.2f, loop %.1fms%s",
                r.n, r.s.releaseSpeed(), r.s.end, r.s.swingMs, r.s.vBefore, r.s.vMin, loopMs,
                r.cutShort ? "  TIMER CUT SWING SHORT" : "");
        return r;
    }

    private String mark() {
        while (opModeIsActive()) {
            edges(); bulk(); cat.update();
            telemetry.addLine("WHERE DID THE BALLS GO?");
            telemetry.addLine("A = IN   dpad_down = SHORT   dpad_up = LONG");
            telemetry.addLine("B = hit rim / bounced out   X = don't count");
            telemetry.update();
            if (eA) return "IN";
            if (eDown) return "SHORT";
            if (eUp) return "LONG";
            if (eB) return "RIM";
            if (eX) return "NOCOUNT";
        }
        return "NOCOUNT";
    }

    // =====================================================================================
    // Save
    // =====================================================================================
    private void finish() {
        // release speed vs battery voltage over every loaded shot: v = A*volts + B
        List<double[]> pts = new ArrayList<>();
        for (Rec r : recs) if (r.balls == Catapult.BALLS_PER_SHOT && r.s.releaseSpeed() > 0.5) pts.add(new double[]{r.s.vBefore, r.s.releaseSpeed()});
        if (pts.size() >= 4) {
            double mx = 0, my = 0;
            for (double[] p : pts) { mx += p[0]; my += p[1]; }
            mx /= pts.size(); my /= pts.size();
            double sxx = 0, sxy = 0;
            for (double[] p : pts) { sxx += (p[0] - mx) * (p[0] - mx); sxy += (p[0] - mx) * (p[1] - my); }
            if (sxx > 0.02) {
                Catapult.SPEED_A = sxy / sxx; Catapult.SPEED_B = my - Catapult.SPEED_A * mx;
                report.add(String.format(Locale.US, "Speed vs battery: %.2f m/s per volt", Catapult.SPEED_A));
            } else report.add("Speed vs battery: not enough voltage spread to fit (run again on a used battery)");
        }

        boolean ok = Catapult.saveTune(null);
        boolean ok2 = writeCsvs();
        report.add(ok ? "Saved catapult_tune.txt (Catapult loads it automatically)" : "FAILED to save catapult_tune.txt");
        report.add(ok2 ? "Saved catapult_shots.csv + catapult_samples.csv in /sdcard/FIRST" : "FAILED to save CSVs");

        cat.load();
        while (opModeIsActive()) {
            bulk(); cat.update();
            telemetry.addLine("=== DONE: photo this screen, or pull the CSVs and send them ===");
            for (String s : report) telemetry.addLine(s);
            telemetry.addLine(String.format(Locale.US, "HOLD %.2f  TOP %.1f  STOP %s  RELEASE %.1f  TIMEOUT %.2f  BALLS %d",
                    Catapult.HOLD_POWER, Catapult.TOP_ANGLE, Catapult.HAS_TOP_STOP, Catapult.RELEASE_ANGLE,
                    Catapult.FIRE_TIMEOUT, Catapult.BALLS_PER_SHOT));
            telemetry.update();
        }
    }

    private boolean writeCsvs() {
        try (FileWriter w = new FileWriter(new File(AppUtil.FIRST_FOLDER, "catapult_shots.csv"))) {
            w.write("shot,kind,balls,dist_in,result,mode,end,v_before,v_min,release_mps,peak_dps,swing_ms,start_deg,end_deg,cut_short\n");
            for (Rec r : recs)
                w.write(String.format(Locale.US, "%d,%s,%d,%.1f,%s,%s,%s,%.2f,%.2f,%.3f,%.0f,%.0f,%.1f,%.1f,%b\n",
                        r.n, r.kind, r.balls, r.dist, r.result, r.s.mode, r.s.end, r.s.vBefore, r.s.vMin,
                        r.s.releaseSpeed(), r.s.peakDegPerSec, r.s.swingMs, r.s.startAngle, r.s.endAngle, r.cutShort));
        } catch (Exception e) { return false; }
        try (FileWriter w = new FileWriter(new File(AppUtil.FIRST_FOLDER, "catapult_samples.csv"))) {
            w.write("shot,kind,t_ms,angle_deg,vel_dps,power,volts\n");
            for (String s : samples) w.write(s + "\n");
        } catch (Exception e) { return false; }
        return true;
    }

    // =====================================================================================
    // Helpers
    // =====================================================================================
    private void bulk() { for (LynxModule h : hubs) h.clearBulkCache(); }

    private void spin(String title, String... lines) {
        edges(); bulk(); cat.update();
        if (followerActive && follower != null) follower.update();
        telemetry.addLine(title);
        for (String l : lines) telemetry.addLine(l);
        if (!lastMsg.isEmpty()) telemetry.addLine("Last: " + lastMsg);
        telemetry.addData("Catapult", cat.status());
        telemetry.addData("Battery", "%.2f V", robot.controlHubVoltage);
        telemetry.update();
    }

    private boolean ask(String title, String... lines) {
        robot.updateVoltage();
        while (opModeIsActive()) {
            String[] all = new String[lines.length + 1];
            System.arraycopy(lines, 0, all, 0, lines.length);
            all[lines.length] = "A = go   B = skip";
            spin(title, all);
            if (eA) return true;
            if (eB) return false;
        }
        return false;
    }

    private void show(String title, String... lines) { spin(title, lines); }

    private void waitA() { while (opModeIsActive()) { spin("Press A"); if (eA) return; } }

    /**
     * ADDED Dec 6: drive the arm into its bottom stop and re-zero, before asking for balls. Was: the load prompt
     * trusted the encoder zero, and in stage 8 (long waits while measuring/entering the distance) the zero could
     * creep up, so the tuner said "load" with the arm far from the bottom. Homing is physical, so it can't drift.
     */
    private void rehome() {
        followerActive = false;
        robot.drive(0, 0, 0);
        cat.home();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && cat.state() == Catapult.State.HOMING && t.seconds() < 3) spin("Pulling the arm down...");
        if (cat.state() == Catapult.State.ERROR) {
            show("ARM DIDN'T HOME", cat.error, "Check the arm can move. Press A to continue.");
            waitA();
            cat.error = "";
            cat.markHomed();
            cat.load();
        }
    }

    private void waitReady(double timeout) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && !cat.isReady() && t.seconds() < timeout) spin("Re-cocking...");
    }

    private void hold(double s) { ElapsedTime t = new ElapsedTime(); while (opModeIsActive() && t.seconds() < s) { bulk(); cat.update(); } }

    private void edges() {
        eA = gamepad1.a && !pA; pA = gamepad1.a;
        eB = gamepad1.b && !pB; pB = gamepad1.b;
        eX = gamepad1.x && !pX; pX = gamepad1.x;
        eY = gamepad1.y && !pY; pY = gamepad1.y;
        eUp = gamepad1.dpad_up && !pUp; pUp = gamepad1.dpad_up;
        eDown = gamepad1.dpad_down && !pDown; pDown = gamepad1.dpad_down;
        eLB = gamepad1.left_bumper && !pLB; pLB = gamepad1.left_bumper;
        eRB = gamepad1.right_bumper && !pRB; pRB = gamepad1.right_bumper;
    }

    private double meanSpeed(String kind, int balls) {
        List<Double> v = new ArrayList<>();
        for (Rec r : recs) if (r.kind.equals(kind) && r.balls == balls) v.add(r.s.releaseSpeed());
        return mean(v);
    }

    private static double mean(List<Double> L) { if (L.isEmpty()) return Double.NaN; double s = 0; for (double x : L) s += x; return s / L.size(); }
    private static double max(List<Double> L) { double m = -1e9; for (double x : L) m = Math.max(m, x); return m; }
}
