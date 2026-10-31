#!/usr/bin/env python3
"""
BASS servo sweep: oscillates one servo over a grid of frequencies and amplitudes.

The Pi has no way to measure the servo's real position, so film the servo with a phone
while this runs; analyze_sweep.py measures the real swing from the video and plots it.

Run on the Pi with the web app stopped (both use the PCA9685):
    sudo systemctl stop bass
    python3 ~/BASS/tests/sweep/sweep_test.py --batch 1        # then --batch 2, --batch 3
    sudo systemctl start bass

    python3 ~/BASS/tests/sweep/sweep_test.py --batch 1 --dry-run   # print the schedule only, no servo
"""

import argparse
import csv
import math
import os
import subprocess
import sys
import time

# --- SWEEP GRID ---
FREQS_HZ = [0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0]
BATCHES = {1: [10, 20, 30], 2: [40, 50, 60], 3: [70, 80, 90]}   # amplitudes (deg) per batch

# --- TIMING (seconds) ---
SETTLE_S = 2.0          # oscillate before the recorded window starts
RECORD_CYCLES = 2       # record at least this many cycles...
MIN_RECORD_S = 3.0      # ...and at least this long
REST_S = 1.5            # hold centre between points (also separates points in the video)
SYNC_AMP_DEG = 45       # sync "blip": jump this far from centre...
SYNC_HOLD_S = 0.6       # ...for this long
PRE_SYNC_S = 3.0        # centre hold before the first blip
POST_SYNC_S = 2.0       # centre hold after each blip

# --- SERVO (same settings as my_app.py) ---
CHANNEL = 0
CENTER_DEG = 90
MIN_PULSE, MAX_PULSE = 750, 2250
UPDATE_S = 0.01         # command update period (PCA9685 itself outputs at 50 Hz)

# repo-level recordings/ folder, so the files show up in the web GUI's Recordings list
REC_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "recordings"))


def build_schedule(amps, freqs=FREQS_HZ):
    """List of segments with planned start/end times (s from t=0). Pure: no hardware, no sleeping."""
    seg = []
    t = 0.0

    def add(kind, dur, **kw):
        nonlocal t
        seg.append(dict(kind=kind, start=t, end=t + dur, **kw))
        t += dur

    add("hold", PRE_SYNC_S)
    add("sync", SYNC_HOLD_S)
    add("hold", POST_SYNC_S)
    index = 0
    # Frequency outer, amplitude inner: the hardest (fast, wide) points come last
    for f in freqs:
        for a in amps:
            record = max(RECORD_CYCLES / f, MIN_RECORD_S)
            start = t
            add("point", SETTLE_S + record, index=index, freq=f, amp=a,
                record_start=start + SETTLE_S, record_end=start + SETTLE_S + record)
            add("hold", REST_S)
            index += 1
    add("hold", PRE_SYNC_S)     # the end sync needs the same still lead-in as the first one
    add("sync", SYNC_HOLD_S)
    add("hold", PRE_SYNC_S)
    return seg


def command_angle(segment, t):
    """Commanded servo angle (deg) at time t inside the given segment."""
    if segment["kind"] == "sync":
        return CENTER_DEG + SYNC_AMP_DEG
    if segment["kind"] == "point":
        phase = 2 * math.pi * segment["freq"] * (t - segment["start"])
        return max(0.0, min(180.0, CENTER_DEG + segment["amp"] * math.sin(phase)))
    return CENTER_DEG


def angle_at(schedule, t):
    for s in schedule:
        if s["start"] <= t < s["end"]:
            return command_angle(s, t)
    return CENTER_DEG


def write_schedule(schedule, path, batch):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["event", "batch", "index", "freq_hz", "amp_cmd_deg", "t_start_s", "t_end_s",
                    "record_start_s", "record_end_s"])
        for s in schedule:
            if s["kind"] == "sync":
                w.writerow(["sync", batch, "", "", SYNC_AMP_DEG, f"{s['start']:.4f}", f"{s['end']:.4f}", "", ""])
            elif s["kind"] == "point":
                w.writerow(["point", batch, s["index"], s["freq"], s["amp"], f"{s['start']:.4f}", f"{s['end']:.4f}",
                            f"{s['record_start']:.4f}", f"{s['record_end']:.4f}"])


def run(schedule, channel):
    import board
    import busio
    import adafruit_pca9685
    from adafruit_motor import servo

    pca = adafruit_pca9685.PCA9685(busio.I2C(board.SCL, board.SDA))
    pca.frequency = 50
    srv = servo.Servo(pca.channels[channel], min_pulse=MIN_PULSE, max_pulse=MAX_PULSE)
    total = schedule[-1]["end"]
    points = [s for s in schedule if s["kind"] == "point"]
    try:
        t0 = time.monotonic()
        i = 0
        shown = -1
        while True:
            t = time.monotonic() - t0
            if t >= total:
                break
            while schedule[i]["end"] <= t:
                i += 1
            s = schedule[i]
            srv.angle = command_angle(s, t)
            if s["kind"] == "point" and s["index"] != shown:
                shown = s["index"]
                print(f"  point {shown + 1}/{len(points)}: {s['freq']} Hz x {s['amp']} deg"
                      f"   ({total - t:.0f} s left)", flush=True)
            time.sleep(UPDATE_S)
        return True
    except KeyboardInterrupt:
        print("\nStopped early.")
        return False
    finally:
        srv.angle = CENTER_DEG
        time.sleep(0.5)
        pca.channels[channel].duty_cycle = 0     # release the servo


def main():
    ap = argparse.ArgumentParser(description="BASS servo frequency/amplitude sweep (film it with a phone).")
    ap.add_argument("--batch", type=int, choices=sorted(BATCHES), required=True,
                    help="1: 10-30 deg, 2: 40-60 deg, 3: 70-90 deg")
    ap.add_argument("--channel", type=int, default=CHANNEL, help="PCA9685 channel (default 0)")
    ap.add_argument("--dry-run", action="store_true", help="print the schedule, don't move the servo")
    ap.add_argument("--force", action="store_true", help="run even if the bass web app is active")
    args = ap.parse_args()

    schedule = build_schedule(BATCHES[args.batch])
    points = [s for s in schedule if s["kind"] == "point"]
    total = schedule[-1]["end"]
    print(f"Batch {args.batch}: amplitudes {BATCHES[args.batch]} deg, {len(FREQS_HZ)} frequencies "
          f"({FREQS_HZ[0]}-{FREQS_HZ[-1]} Hz), {len(points)} points, {total / 60:.1f} min")
    if args.dry_run:
        for s in points:
            print(f"  {s['start']:7.1f} s  {s['freq']:>5} Hz x {s['amp']:>2} deg   record "
                  f"{s['record_start']:7.1f}-{s['record_end']:7.1f} s")
        return

    if not args.force and subprocess.run(["systemctl", "is-active", "--quiet", "bass"]).returncode == 0:
        sys.exit("The bass web app is running and also drives the servo. Stop it first:\n"
                 "    sudo systemctl stop bass\n(or pass --force)")

    os.makedirs(REC_DIR, exist_ok=True)
    path = os.path.join(REC_DIR, time.strftime(f"sweep_%Y%m%d_%H%M%S_b{args.batch}.csv"))
    write_schedule(schedule, path, args.batch)
    print(f"Schedule saved to {path}")
    print("Start filming now. The sweep begins in 5 s with a centre hold, then a quick 'sync' jump.")
    time.sleep(5)
    done = run(schedule, args.channel)
    print("Done." if done else "The schedule file still lists every point; the analysis skips points that never ran.")
    print("Stop filming after the final sync jump. Then: sudo systemctl start bass")


if __name__ == "__main__":
    main()
