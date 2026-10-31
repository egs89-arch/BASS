#!/usr/bin/env python3
"""
Measures the servo's real swing from phone videos of sweep_test.py and plots it.

Put one coloured sticker on the horn tip and a different colour on the pivot (shaft centre),
film straight down the shaft, then on your PC:

    pip install opencv-python numpy matplotlib
    python tests/sweep/analyze_sweep.py batch1.mp4 sweep_..._b1.csv  batch2.mp4 sweep_..._b2.csv  ... --tip pink --pivot green

Outputs (next to the first video unless --out is given):
    sweep_results.csv     one row per test point
    sweep_heatmaps.png    tracking ratio and phase lag over frequency x amplitude
    sweep_lines.png       tracking ratio vs frequency, one line per amplitude
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

# OpenCV HSV ranges (hue 0-179). Widen these if a sticker isn't detected.
COLORS = {
    "pink":   [((140, 70, 80), (170, 255, 255))],
    "red":    [((0, 120, 80), (8, 255, 255)), ((172, 120, 80), (179, 255, 255))],
    "orange": [((9, 120, 100), (22, 255, 255))],
    "yellow": [((23, 100, 100), (35, 255, 255))],
    "green":  [((40, 80, 60), (85, 255, 255))],
    "blue":   [((95, 100, 60), (130, 255, 255))],
}
MIN_AREA_PX = 12
SYNC_MIN_DEG = 10        # the sync jump must move the tip at least this far
STABLE_STD_DEG = 1.5     # "holding still" = angle std below this
SLOW_DPS = 60            # points slower than this (commanded peak speed) are used for calibration
DC5535_SPEED_DPS = (300, 667)   # spec 0.20-0.09 s/60deg, for the predicted-limit lines


# ---------------- video -> angle trace ----------------
def find_blob(hsv, ranges, cv2):
    mask = None
    for lo, hi in ranges:
        m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = m if mask is None else (mask | m)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, cents = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return None
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[best, cv2.CC_STAT_AREA] < MIN_AREA_PX:
        return None
    return cents[best]


def track(video, tip, pivot, pivot_xy, cv2):
    cap = cv2.VideoCapture(video)
    if not cap.isOpened():
        sys.exit(f"Can't open video: {video}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    times, tips, pivots = [], [], []
    frame_no = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        ms = cap.get(cv2.CAP_PROP_POS_MSEC)
        times.append(ms / 1000.0 if ms > 0 or frame_no == 0 else frame_no / fps)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        tips.append(find_blob(hsv, COLORS[tip], cv2))
        if pivot_xy is None:
            pivots.append(find_blob(hsv, COLORS[pivot], cv2))
        frame_no += 1
    cap.release()
    if frame_no == 0:
        sys.exit(f"No frames read from {video}")
    t = np.array(times)
    if np.any(np.diff(t) <= 0):          # some containers give bad timestamps: fall back to fps
        t = np.arange(frame_no) / fps

    if pivot_xy is None:
        found = [p for p in pivots if p is not None]
        if len(found) < 0.2 * frame_no:
            sys.exit(f"Pivot sticker ({pivot}) found in only {len(found)}/{frame_no} frames; "
                     f"check --pivot or give --pivot-xy X,Y")
        pivot_xy = np.median(np.array(found), axis=0)

    ang = np.full(frame_no, np.nan)
    for i, p in enumerate(tips):
        if p is not None:
            ang[i] = math.atan2(-(p[1] - pivot_xy[1]), p[0] - pivot_xy[0])
    good = ~np.isnan(ang)
    if good.sum() < 0.5 * frame_no:
        sys.exit(f"Tip sticker ({tip}) found in only {good.sum()}/{frame_no} frames; check --tip and lighting")
    ang[good] = np.degrees(np.unwrap(ang[good]))
    return t, ang, good.mean()


# ---------------- sync detection ----------------
def find_syncs(t, ang):
    """Times where the tip holds still, jumps by > SYNC_MIN_DEG for ~0.6 s, then holds still again."""
    ok = ~np.isnan(ang)
    def window(a, b):
        sel = ok & (t >= a) & (t < b)
        return ang[sel] if sel.sum() >= 5 else None

    hits = []
    i = 0
    while i < len(t):
        t0 = t[i]
        before, during, after = window(t0 - 2.0, t0 - 0.05), window(t0 + 0.25, t0 + 0.5), window(t0 + 1.0, t0 + 1.8)
        if before is not None and during is not None and after is not None:
            base = np.median(before)
            if (np.std(before) < STABLE_STD_DEG and np.std(after) < STABLE_STD_DEG
                    and abs(np.median(after) - base) < 3
                    and abs(np.median(during) - base) > SYNC_MIN_DEG):
                # precise time: first frame past half of the jump
                half = base + (np.median(during) - base) / 2
                j = i
                while j < len(t) and t[j] < t0 + 0.5 and (np.isnan(ang[j]) or
                                                          (ang[j] - half) * np.sign(np.median(during) - base) < 0):
                    j += 1
                if 0 < j < len(t) and not np.isnan(ang[j - 1]) and not np.isnan(ang[j]) and ang[j] != ang[j - 1]:
                    frac = (half - ang[j - 1]) / (ang[j] - ang[j - 1])
                    hits.append(t[j - 1] + frac * (t[j] - t[j - 1]))
                else:
                    hits.append(t[min(j, len(t) - 1)])
                i = int(np.searchsorted(t, t0 + 2.0))
                continue
        i += 1
    return hits


# ---------------- fitting ----------------
def fit_point(tp, y, f):
    """Least-squares y = a sin(wt) + b cos(wt) + c. Returns amplitude, lag (deg), rms residual."""
    w = 2 * math.pi * f
    A = np.column_stack([np.sin(w * tp), np.cos(w * tp), np.ones_like(tp)])
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    a, b, _ = coef
    resid = y - A @ coef
    lag = math.degrees(math.atan2(-b, a))      # y = amp*sin(wt - lag)
    return math.hypot(a, b), lag, float(np.sqrt(np.mean(resid ** 2)))


def wrap180(x):
    return (x + 180.0) % 360.0 - 180.0


def analyze(video, schedule_csv, tip, pivot, pivot_xy, cv2):
    rows = list(csv.DictReader(open(schedule_csv, newline="")))
    syncs_pi = [float(r["t_start_s"]) for r in rows if r["event"] == "sync"]
    points = [r for r in rows if r["event"] == "point"]
    if len(syncs_pi) != 2:
        sys.exit(f"{schedule_csv}: expected 2 sync events, found {len(syncs_pi)}")

    t, ang, found_frac = track(video, tip, pivot, pivot_xy, cv2)
    hits = find_syncs(t, ang)
    print(f"{os.path.basename(video)}: {len(t)} frames, {len(t) / max(t[-1], 1e-9):.1f} fps, "
          f"tip found in {found_frac:.0%} of frames, sync jumps found: {len(hits)}")
    if len(hits) < 1:
        sys.exit("No sync jump found. Start filming before the sweep starts, and keep the tip sticker visible.")
    tv1 = hits[0]
    if len(hits) >= 2:
        # first and last sync give offset and clock-rate difference between phone and Pi
        tv2 = hits[-1]
        scale = (tv2 - tv1) / (syncs_pi[1] - syncs_pi[0])
        if abs(scale - 1) > 0.01:
            print(f"  warning: sync spacing differs from the schedule by {abs(scale - 1):.1%}; "
                  f"using only the first sync")
            scale = 1.0
    else:
        print("  only the first sync jump found (video stopped early?); assuming phone and Pi clocks run at the same rate")
        scale = 1.0
    to_pi = lambda tv: syncs_pi[0] + (tv - tv1) / scale
    tpi = to_pi(t)

    out = []
    for r in points:
        f, amp_cmd = float(r["freq_hz"]), float(r["amp_cmd_deg"])
        start, rs, re_ = float(r["t_start_s"]), float(r["record_start_s"]), float(r["record_end_s"])
        sel = (~np.isnan(ang)) & (tpi >= rs + 0.15) & (tpi <= re_ - 0.05)
        cycles = (re_ - rs) * f
        if sel.sum() < max(10, 6 * cycles) or tpi[-1] < re_:
            continue                       # not in the video (stopped early) or too few frames
        amp, lag, rms = fit_point(tpi[sel] - start, ang[sel], f)
        out.append(dict(batch=r["batch"], freq_hz=f, amp_cmd_deg=amp_cmd, amp_meas_deg=amp, lag_raw_deg=lag,
                        fit_rms_deg=rms, n_samples=int(sel.sum()), video=os.path.basename(video)))
    print(f"  {len(out)}/{len(points)} points measured")
    return out


def calibrate(results):
    """Real-degrees-per-commanded-degree (k), mounting direction and constant time offset, from the slow points."""
    slow = [r for r in results if 2 * math.pi * r["freq_hz"] * r["amp_cmd_deg"] <= SLOW_DPS]
    if len(slow) < 3:
        sys.exit("Too few slow points to calibrate (need the 0.1-0.5 Hz points in the videos).")
    flip = np.median([math.cos(math.radians(r["lag_raw_deg"])) for r in slow]) < 0
    for r in results:
        r["lag_raw_deg"] = wrap180(r["lag_raw_deg"] + (180 if flip else 0))
    k = float(np.median([r["amp_meas_deg"] / r["amp_cmd_deg"] for r in slow]))
    fs = np.array([r["freq_hz"] for r in slow])
    lags = np.array([r["lag_raw_deg"] for r in slow])
    delay = float(np.sum(fs * lags) / (360 * np.sum(fs ** 2)))   # lag = 360 f delay
    for r in results:
        r["tracking_ratio"] = r["amp_meas_deg"] / (k * r["amp_cmd_deg"])
        r["lag_rel_deg"] = wrap180(r["lag_raw_deg"] - 360 * r["freq_hz"] * delay)
        r["peak_speed_cmd_dps"] = 2 * math.pi * r["freq_hz"] * k * r["amp_cmd_deg"]
    return k, delay, flip


# ---------------- output ----------------
def write_results(results, path):
    cols = ["freq_hz", "amp_cmd_deg", "amp_meas_deg", "tracking_ratio", "lag_rel_deg", "peak_speed_cmd_dps",
            "fit_rms_deg", "n_samples", "batch", "video"]
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in sorted(results, key=lambda r: (r["amp_cmd_deg"], r["freq_hz"])):
            w.writerow([f"{r[c]:.4g}" if isinstance(r[c], float) else r[c] for c in cols])


def edges(vals, log=False):
    v = np.log10(vals) if log else np.asarray(vals, float)
    mid = (v[1:] + v[:-1]) / 2
    e = np.concatenate([[v[0] - (mid[0] - v[0])], mid, [v[-1] + (v[-1] - mid[-1])]])
    return 10 ** e if log else e


def plot(results, k, out_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    freqs = sorted({r["freq_hz"] for r in results})
    amps = sorted({r["amp_cmd_deg"] for r in results})
    ratio = np.full((len(amps), len(freqs)), np.nan)
    lag = np.full_like(ratio, np.nan)
    for r in results:
        i, j = amps.index(r["amp_cmd_deg"]), freqs.index(r["freq_hz"])
        ratio[i, j], lag[i, j] = r["tracking_ratio"], r["lag_rel_deg"]
    lag[ratio < 0.15] = np.nan            # phase is meaningless when the servo barely moves

    fx, ay = edges(freqs, log=True), edges(amps)
    fline = np.geomspace(freqs[0], freqs[-1], 200)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), constrained_layout=True)
    panels = [(axes[0], ratio, "Tracking ratio (measured / commanded amplitude)", "viridis", (0, 1.1)),
              (axes[1], lag, "Phase lag beyond a constant delay (deg)", "magma", (0, max(30, np.nanmax(lag)) if np.isfinite(lag).any() else 90))]
    for ax, data, title, cmap, (vmin, vmax) in panels:
        m = ax.pcolormesh(fx, ay, np.ma.masked_invalid(data), cmap=cmap, vmin=vmin, vmax=vmax, shading="flat")
        fig.colorbar(m, ax=ax)
        ax.set_xscale("log")
        ax.set_xticks(freqs)
        ax.set_xticklabels([f"{f:g}" for f in freqs])
        ax.set_yticks(amps)
        ax.set_xlabel("Commanded frequency (Hz)")
        ax.set_ylabel("Commanded amplitude (deg)")
        ax.set_title(title)
        for spd, style in zip(DC5535_SPEED_DPS, ("--", ":")):
            ax.plot(fline, spd / (2 * math.pi * fline * k), "w" + style, lw=1.5,
                    label=f"spec speed limit {spd} deg/s")
        ax.set_xlim(fx[0], fx[-1])
        ax.set_ylim(ay[0], ay[-1])
    for i, a in enumerate(amps):
        for j, f in enumerate(freqs):
            if np.isfinite(ratio[i, j]):
                axes[0].text(f, a, f"{ratio[i, j]:.2f}", ha="center", va="center", fontsize=6,
                             color="white" if ratio[i, j] < 0.6 else "black")
    if np.isfinite(ratio).sum() >= 4:
        cs = axes[0].contour(freqs, amps, np.nan_to_num(ratio, nan=0), levels=[0.9], colors="red", linewidths=2)
        axes[0].clabel(cs, fmt={0.9: "90%"}, fontsize=8)
    axes[0].legend(loc="lower left", fontsize=7, framealpha=0.8)
    fig.suptitle(f"BASS servo sweep (1 commanded deg = {k:.2f} real deg)")
    p1 = os.path.join(out_dir, "sweep_heatmaps.png")
    fig.savefig(p1, dpi=150)

    fig2, ax = plt.subplots(figsize=(7.5, 5), constrained_layout=True)
    for i, a in enumerate(amps):
        ax.plot(freqs, ratio[i], "o-", label=f"{a:g} deg", color=plt.cm.plasma(i / max(1, len(amps) - 1)))
    ax.set_xscale("log")
    ax.set_xticks(freqs)
    ax.set_xticklabels([f"{f:g}" for f in freqs])
    ax.axhline(0.9, color="gray", ls="--", lw=1)
    ax.set_xlabel("Commanded frequency (Hz)")
    ax.set_ylabel("Tracking ratio")
    ax.set_ylim(0, 1.15)
    ax.set_title("Servo tracking vs frequency")
    ax.legend(title="Amplitude", fontsize=8, ncol=2)
    p2 = os.path.join(out_dir, "sweep_lines.png")
    fig2.savefig(p2, dpi=150)
    return p1, p2


def main():
    ap = argparse.ArgumentParser(description="Measure the servo sweep from phone videos.")
    ap.add_argument("pairs", nargs="+", help="VIDEO SCHEDULE_CSV [VIDEO SCHEDULE_CSV ...]")
    ap.add_argument("--tip", default="pink", choices=sorted(COLORS), help="sticker colour on the horn tip")
    ap.add_argument("--pivot", default="green", choices=sorted(COLORS), help="sticker colour on the pivot")
    ap.add_argument("--pivot-xy", help="pivot pixel position X,Y instead of a pivot sticker")
    ap.add_argument("--out", help="output folder (default: next to the first video)")
    args = ap.parse_args()
    if len(args.pairs) % 2:
        ap.error("give videos and schedule files in pairs: VIDEO SCHEDULE_CSV ...")
    try:
        import cv2
    except ImportError:
        sys.exit("OpenCV is missing: pip install opencv-python numpy matplotlib")
    pivot_xy = np.array([float(v) for v in args.pivot_xy.split(",")]) if args.pivot_xy else None

    results = []
    for video, sched in zip(args.pairs[0::2], args.pairs[1::2]):
        results += analyze(video, sched, args.tip, args.pivot, pivot_xy, cv2)
    if not results:
        sys.exit("No points measured.")
    k, delay, flip = calibrate(results)
    print(f"Calibration: 1 commanded deg = {k:.3f} real deg; constant offset {delay * 1000:.0f} ms removed from lag"
          + ("; servo turns opposite to the video's angle convention (handled)" if flip else ""))

    out_dir = args.out or os.path.dirname(os.path.abspath(args.pairs[0]))
    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, "sweep_results.csv")
    write_results(results, csv_path)
    p1, p2 = plot(results, k, out_dir)
    print(f"Wrote {csv_path}\n      {p1}\n      {p2}")


if __name__ == "__main__":
    main()
