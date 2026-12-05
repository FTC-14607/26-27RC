#!/usr/bin/env python3
"""
Turns the CSVs from the 14607 tuning OpModes into recommended constants.

Usage:
    adb pull /sdcard/FIRST/data/14607/ ./logs
    python3 analyze_tuning.py ./logs            (a folder: reads every CSV in it)
    python3 analyze_tuning.py file1.csv ...     (or specific files)

Standard library only, so it runs on any laptop with Python 3.8+.
Each CSV type is recognized by its file name prefix (catapult_shots_, shot_sweep_, path_summary_,
path_trace_, intake_current_, apriltag_). Unknown files are skipped.
"""

import csv
import math
import os
import statistics
import sys
from collections import defaultdict

# Geometry used to turn launch speed into a height estimate (from CAD + manual, all estimates)
PIVOT_HEIGHT_IN = 10.2      # arm pivot above the floor
ARM_RADIUS_IN = 9.0         # pivot to cup center
RIM_HEIGHT_IN = 57.0        # top of the up cell (estimated from the manual's hive dimensions)
G_IN_S2 = 386.09            # gravity in in/s^2
MIN_SHOTS_FOR_VERDICT = 3


def read_csv(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    clean = []
    source = os.path.basename(path)
    for row in rows:
        values = {k: _num(v) for k, v in row.items() if k is not None}
        values["_file"] = source   # run/mark numbers restart every OpMode session, so keep the file too
        clean.append(values)
    return clean


def _num(value):
    if value is None:
        return None
    try:
        return float(value)
    except ValueError:
        if value in ("true", "false"):
            return value == "true"
        return value


def wilson(made, n, z=1.96):
    """95% Wilson interval for a make rate, so 2-for-2 isn't treated as better than 9-for-10."""
    if n == 0:
        return 0.0, 0.0, 0.0
    p = made / n
    denom = 1 + z * z / n
    center = (p + z * z / (2 * n)) / denom
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / denom
    return p, max(0.0, center - half), min(1.0, center + half)


def apex_height_in(launch_speed_mps, release_angle_deg):
    """Highest point of the ball, assuming it leaves the cup perpendicular to the arm."""
    if launch_speed_mps is None or release_angle_deg is None:
        return None
    v = launch_speed_mps * 39.37
    launch_dir = math.radians(release_angle_deg + 90)
    release_h = PIVOT_HEIGHT_IN + ARM_RADIUS_IN * math.sin(math.radians(release_angle_deg))
    vy = v * math.sin(launch_dir)
    if vy <= 0:
        return release_h
    return release_h + vy * vy / (2 * G_IN_S2)


def mean(values):
    values = [v for v in values if isinstance(v, (int, float)) and not isinstance(v, bool)]
    return statistics.mean(values) if values else float("nan")


def stdev(values):
    values = [v for v in values if isinstance(v, (int, float)) and not isinstance(v, bool)]
    return statistics.stdev(values) if len(values) > 1 else 0.0


# ------------------------------------------------------------------ catapult
def analyze_catapult(rows, out):
    out.append("## Catapult (catapult_shots)")
    if not rows:
        out.append("No shots logged.\n")
        return
    groups = defaultdict(list)
    for r in rows:
        key = (r.get("fire_power"), r.get("release_ticks_setting"), r.get("balls"))
        groups[key].append(r)

    out.append("| fire power | release ticks | balls | shots | made | make rate (95% low) | launch m/s (sd) | est. apex in | overshoot ticks | timeouts |")
    out.append("|---|---|---|---|---|---|---|---|---|---|")
    best = None
    for key in sorted(groups, key=lambda k: tuple(-1 if x is None else x for x in k)):
        shots = groups[key]
        recorded = [s for s in shots if s.get("result") not in (None, "none")]
        made = sum(1 for s in recorded if s.get("result") == "made")
        rate, low, _ = wilson(made, len(recorded))
        speeds = [s.get("launch_speed_est_mps") for s in shots]
        apexes = [apex_height_in(s.get("launch_speed_est_mps"), s.get("release_angle_deg")) for s in shots]
        overshoot = [s["release_travel_ticks"] - s["release_ticks_setting"] for s in shots
                     if isinstance(s.get("release_travel_ticks"), float) and isinstance(s.get("release_ticks_setting"), float)]
        timeouts = sum(1 for s in shots if s.get("timed_out") is True)
        out.append(f"| {key[0]} | {key[1]:.0f} | {key[2]:.0f} | {len(shots)} | {made} | "
                   f"{rate:.0%} ({low:.0%}) | {mean(speeds):.2f} ({stdev(speeds):.2f}) | "
                   f"{mean(apexes):.1f} | {mean(overshoot):+.0f} | {timeouts} |")
        if len(recorded) >= MIN_SHOTS_FOR_VERDICT and (best is None or low > best[1]):
            best = (key, low, rate, mean(apexes))

    out.append("")
    all_apex = [apex_height_in(s.get("launch_speed_est_mps"), s.get("release_angle_deg")) for s in rows]
    all_apex = [a for a in all_apex if a is not None]
    if all_apex:
        margin = max(all_apex) - RIM_HEIGHT_IN
        out.append(f"Highest estimated apex: {max(all_apex):.1f} in vs rim ~{RIM_HEIGHT_IN:.0f} in "
                   f"({'clears by' if margin >= 0 else 'SHORT by'} {abs(margin):.1f} in). "
                   "Apex assumes the ball leaves perpendicular to the arm and TICKS_PER_ARM_DEGREE is calibrated.")
    if any(s.get("timed_out") is True for s in rows):
        out.append("WARNING: some shots timed out (arm never reached RELEASE_TICKS). Lower RELEASE_TICKS or check the arm.")
    if best:
        (power, ticks, balls), low, rate, apex = best
        out.append(f"\n**Recommended:** FIRE_POWER = {power}, RELEASE_TICKS = {ticks:.0f}, load {balls:.0f} balls "
                   f"({rate:.0%} made, worst case {low:.0%}).")
    else:
        out.append(f"\nNot enough recorded results yet (need {MIN_SHOTS_FOR_VERDICT}+ per setting).")
    out.append("")


# ------------------------------------------------------------------ sweep
def analyze_sweep(rows, out):
    out.append("## Shot sweep (shot_sweep)")
    recorded = [r for r in rows if r.get("result") not in (None, "none")]
    if not recorded:
        out.append("No recorded results.\n")
        return
    groups = defaultdict(list)
    for r in recorded:
        groups[(r.get("spot"), r.get("release_ticks"))].append(r)

    ranking = []
    for (spot, ticks), shots in groups.items():
        made = sum(1 for s in shots if s["result"] == "made")
        rate, low, high = wilson(made, len(shots))
        misses = defaultdict(int)
        for s in shots:
            if s["result"] != "made":
                misses[s["result"]] += 1
        ranking.append((low, rate, spot, ticks, len(shots), made, mean([s["x"] for s in shots]),
                        mean([s["y"] for s in shots]), mean([s["heading_deg"] for s in shots]),
                        mean([s["pose_error_in"] for s in shots]), dict(misses)))
    ranking.sort(reverse=True)

    out.append("| rank | spot | release ticks | shots | made | rate (95% low) | x | y | heading | pose err in | misses |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for i, (low, rate, spot, ticks, n, made, x, y, h, err, misses) in enumerate(ranking, 1):
        spot_label = "manual" if spot == -1 else f"{spot:.0f}"
        out.append(f"| {i} | {spot_label} | {ticks:.0f} | {n} | {made} | {rate:.0%} ({low:.0%}) | "
                   f"{x:.1f} | {y:.1f} | {h:.0f} | {err:.1f} | {misses} |")

    good = [r for r in ranking if r[4] >= MIN_SHOTS_FOR_VERDICT and r[2] != -1]
    if good:
        low, rate, spot, ticks, n, made, x, y, h, err, misses = good[0]
        out.append(f"\n**Best spot so far:** spot {spot:.0f} at x={x:.1f}, y={y:.1f}, heading {h:.0f} deg "
                   f"with RELEASE_TICKS={ticks:.0f}: {made}/{n} ({rate:.0%}, worst case {low:.0%}).")
        short = sum(1 for r in recorded if r["result"] == "short")
        long_ = sum(1 for r in recorded if r["result"] == "long")
        if short > 2 * max(1, long_):
            out.append("Most misses are SHORT: move closer or raise RELEASE_TICKS.")
        elif long_ > 2 * max(1, short):
            out.append("Most misses are LONG: move back or lower RELEASE_TICKS.")
    else:
        out.append(f"\nNeed {MIN_SHOTS_FOR_VERDICT}+ recorded shots at a grid spot for a verdict.")
    out.append("")


# ------------------------------------------------------------------ path
def analyze_path(summary_rows, trace_rows, out):
    out.append("## Pedro path check (path_summary)")
    if not summary_rows:
        out.append("No completed runs.\n")
        return
    by_test = defaultdict(list)
    for r in summary_rows:
        by_test[r["test"]].append(r)
    out.append("| test | runs | time s (max) | max error in (worst) | end error in (worst) | end heading deg (worst) |")
    out.append("|---|---|---|---|---|---|")
    verdicts = []
    for test, runs in sorted(by_test.items()):
        worst_max = max(r["max_error_in"] for r in runs)
        worst_end = max(r["end_error_in"] for r in runs)
        worst_head = max(abs(r["end_heading_err_deg"]) for r in runs)
        out.append(f"| {test} | {len(runs)} | {mean([r['follow_s'] for r in runs]):.2f} "
                   f"({max(r['follow_s'] for r in runs):.2f}) | {mean([r['max_error_in'] for r in runs]):.2f} ({worst_max:.2f}) | "
                   f"{mean([r['end_error_in'] for r in runs]):.2f} ({worst_end:.2f}) | {worst_head:.1f} |")
        if test != "PARK" and (worst_end > 1.0 or worst_max > 2.0 or worst_head > 3.0):
            verdicts.append(test)
    out.append("")
    if verdicts:
        out.append(f"Re-tune needed for: {', '.join(verdicts)} (end error > 1 in, path error > 2 in, or heading > 3 deg).")
    else:
        out.append("Existing Pedro tune looks good: no re-tune needed.")
    park = by_test.get("PARK", [])
    if park:
        worst = max(r["follow_s"] for r in park)
        out.append(f"\n**Park warning:** worst park drive was {worst:.2f} s. "
                   f"Set the park rumble at {worst + 2.0:.1f} s before the end of the match (2 s buffer).")

    if trace_rows:
        # oscillation check: how many times cross-track error crosses back over 0.5 in near the end of each run
        by_run = defaultdict(list)
        for r in trace_rows:
            by_run[(r["_file"], r["run"])].append(r)
        oscillating = []
        for run, pts in by_run.items():
            tail = [p["cross_track_in"] for p in pts[-40:]]
            crossings = sum(1 for a, b in zip(tail, tail[1:]) if (a > 0.5) != (b > 0.5))
            if crossings >= 4:
                oscillating.append(f"{run[0]} run {int(run[1])}")
        if oscillating:
            out.append(f"Runs {oscillating} oscillate at the end: lower the secondary (small-error) gains.")
    out.append("")


# ------------------------------------------------------------------ intake
def analyze_intake(rows, out):
    out.append("## Intake jam (intake_current)")
    if not rows:
        out.append("No data.\n")
        return
    by_label = defaultdict(list)
    for r in rows:
        by_label[r["label"]].append(max(r["current_left_a"], r["current_right_a"]))
    for label in ("empty", "ball", "jam"):
        vals = by_label.get(label, [])
        if vals:
            vals.sort()
            p95 = vals[int(0.95 * (len(vals) - 1))]
            p5 = vals[int(0.05 * (len(vals) - 1))]
            out.append(f"- {label}: {len(vals)} samples, median {statistics.median(vals):.2f} A, "
                       f"5th pct {p5:.2f} A, 95th pct {p95:.2f} A")
    normal = sorted(by_label.get("empty", []) + by_label.get("ball", []))
    jam = sorted(by_label.get("jam", []))
    if normal and jam:
        normal_hi = normal[int(0.99 * (len(normal) - 1))]
        jam_lo = jam[int(0.10 * (len(jam) - 1))]
        if jam_lo > normal_hi:
            out.append(f"\n**Recommended:** JAM_CURRENT = {(normal_hi + jam_lo) / 2:.2f} A "
                       "(must stay above it for ~0.15 s before reversing).")
        else:
            out.append("\nJam and normal currents overlap. Use current above "
                       f"{normal_hi:.2f} A held for 0.3 s, or intake speed dropping, instead of current alone.")
    out.append("")


# ------------------------------------------------------------------ apriltag
def analyze_apriltag(rows, out):
    out.append("## AprilTag (apriltag)")
    if not rows:
        out.append("No detections logged.\n")
        return
    marked = defaultdict(list)
    for r in rows:
        if r.get("mark", 0) and r["mark"] > 0:
            marked[(r["_file"], r["mark"], r["tag_id"])].append(r)
    if marked:
        out.append("Noise while stopped (per mark and tag):")
        out.append("| mark | tag | frames | range in | range sd | bearing sd deg | yaw sd deg |")
        out.append("|---|---|---|---|---|---|---|")
        noise_by_range = []
        for (_, mark, tag), pts in sorted(marked.items()):
            rng = [p["range_in"] for p in pts]
            out.append(f"| {mark:.0f} | {tag:.0f} | {len(pts)} | {mean(rng):.1f} | {stdev(rng):.2f} | "
                       f"{stdev([p['bearing_deg'] for p in pts]):.2f} | {stdev([p['tag_yaw_deg'] for p in pts]):.2f} |")
            if len(pts) > 3:
                noise_by_range.append((mean(rng), stdev(rng)))
        if len(noise_by_range) >= 2:
            noise_by_range.sort()
            out.append(f"\nRange noise goes from {noise_by_range[0][1]:.2f} in at {noise_by_range[0][0]:.0f} in "
                       f"to {noise_by_range[-1][1]:.2f} in at {noise_by_range[-1][0]:.0f} in. "
                       "Use this to weight tag readings by distance when fusing them into Pedro.")
    ages = [r["frame_age_ms"] for r in rows if isinstance(r.get("frame_age_ms"), float)]
    if ages:
        out.append(f"\nFrame age when read: median {statistics.median(ages):.0f} ms, worst {max(ages):.0f} ms "
                   "(this is the latency to compensate for).")
    by_settings = defaultdict(lambda: [0, set()])
    for r in rows:
        key = (r["decimation"], r["exposure_ms"], r["gain"])
        by_settings[key][0] += 1
        by_settings[key][1].add(round(r["time_s"], 1))
    out.append("\n| decimation | exposure ms | gain | detections | avg fps |")
    out.append("|---|---|---|---|---|")
    fps_by = defaultdict(list)
    for r in rows:
        fps_by[(r["decimation"], r["exposure_ms"], r["gain"])].append(r["fps"])
    for key, (count, _) in sorted(by_settings.items()):
        out.append(f"| {key[0]:.0f} | {key[1]:.0f} | {key[2]:.0f} | {count} | {mean(fps_by[key]):.1f} |")
    moving = [r for r in rows if isinstance(r.get("robot_speed_ips"), float) and r["robot_speed_ips"] > 10]
    if moving:
        out.append(f"\n{len(moving)} detections while moving faster than 10 in/s (motion-blur check passed at those settings).")
    out.append("")


# ------------------------------------------------------------------ main
def collect(paths):
    files = []
    for p in paths:
        if os.path.isdir(p):
            for name in sorted(os.listdir(p)):
                if name.endswith(".csv"):
                    files.append(os.path.join(p, name))
        elif p.endswith(".csv"):
            files.append(p)
    return files


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 1
    data = defaultdict(list)
    prefixes = ["catapult_shots", "catapult_trace", "shot_sweep", "path_summary", "path_trace",
                "intake_current", "apriltag"]
    for path in collect(argv[1:]):
        base = os.path.basename(path)
        for prefix in prefixes:
            if base.startswith(prefix + "_"):
                data[prefix].extend(read_csv(path))
                break

    out = ["# 14607 tuning report", ""]
    if data["catapult_shots"]:
        analyze_catapult(data["catapult_shots"], out)
    if data["shot_sweep"]:
        analyze_sweep(data["shot_sweep"], out)
    if data["path_summary"]:
        analyze_path(data["path_summary"], data["path_trace"], out)
    if data["intake_current"]:
        analyze_intake(data["intake_current"], out)
    if data["apriltag"]:
        analyze_apriltag(data["apriltag"], out)
    if len(out) == 2:
        out.append("No recognized CSV files found.")
    print("\n".join(out))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
