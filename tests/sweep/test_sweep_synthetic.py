"""Synthetic end-to-end test: simulated servo -> fake phone videos -> analyze_sweep.py -> compare with ground truth.

Run:  python tests/sweep/test_sweep_synthetic.py   (about 5 minutes; --reuse keeps existing videos)

The simulated servo has a known real-degree scale, speed limit, latency and mounting direction,
and the "phone" has its own clock offset and drift, so the analysis has to recover everything itself.
"""
import csv, math, os, sys
import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sweep_test as st
from analyze_sweep import fit_point, wrap180, SLOW_DPS

OUT = os.path.join(HERE, "synthetic")
os.makedirs(OUT, exist_ok=True)

K_TRUE = 0.75            # real deg per commanded deg
SPEED_REAL = 450.0       # real deg/s speed limit
LATENCY = 0.025          # s
TAU = 0.010              # s, first-order smoothing
SIGN = -1                # servo turns opposite to the video's angle convention
FPS = 60.0
VIDEO_LEAD = 4.0         # video starts 4 s before the sweep's t=0
DRIFT = 80e-6            # phone clock runs 80 ppm fast
W, H, PIV, R = 320, 240, (160, 150), 90
rng = np.random.default_rng(1)
BG = np.clip(128 + rng.normal(0, 6, (H, W, 3)), 0, 255).astype(np.uint8)


def simulate(schedule, t_end, dt=0.001):
    """Servo position (commanded-deg units) at 1 kHz from t=-VIDEO_LEAD to t_end."""
    ts = np.arange(-VIDEO_LEAD, t_end, dt)
    cmd = np.array([75.0 if t < 0 else st.angle_at(schedule, t - LATENCY) if t - LATENCY >= 0 else st.CENTER_DEG
                    for t in ts])
    p = np.empty_like(ts)
    p[0] = 75.0
    vmax = SPEED_REAL / K_TRUE * dt
    for i in range(1, len(ts)):
        target = p[i - 1] + (cmd[i] - p[i - 1]) * min(1.0, dt / TAU)
        p[i] = p[i - 1] + max(-vmax, min(vmax, target - p[i - 1]))
    return ts, p


def make_video(path, ts, p):
    t_end_video = (ts[-1] + VIDEO_LEAD) * (1 + DRIFT)
    n = int(t_end_video * FPS)
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    for f in range(n):
        tv = f / FPS
        tpi = tv / (1 + DRIFT) - VIDEO_LEAD
        pos = np.interp(tpi, ts, p)
        real = K_TRUE * (pos - st.CENTER_DEG)
        th = math.radians(90 + SIGN * real)
        img = BG.copy()
        cv2.circle(img, PIV, 6, (60, 200, 60), -1)                       # green pivot
        if rng.random() > 0.01:                                          # 1% of frames: tip not detected
            x = PIV[0] + R * math.cos(th) + rng.normal(0, 0.4)
            y = PIV[1] - R * math.sin(th) + rng.normal(0, 0.4)
            cv2.circle(img, (int(round(x)), int(round(y))), 7, (147, 20, 255), -1)   # hot pink tip
        vw.write(img)
    vw.release()


truth = {}
args = []
for batch in (1, 2, 3):
    sched = st.build_schedule(st.BATCHES[batch])
    csv_path = os.path.join(OUT, f"sweep_b{batch}.csv")
    st.write_schedule(sched, csv_path, batch)
    ts, p = simulate(sched, sched[-1]["end"] + 2.0)
    vid = os.path.join(OUT, f"batch{batch}.mp4")
    if not ("--reuse" in sys.argv and os.path.exists(vid)):
        make_video(vid, ts, p)
    args += [vid, csv_path]
    # ground truth: fit the true real-degree motion directly (no camera, no sync)
    real = SIGN * K_TRUE * (p - st.CENTER_DEG)
    for s in sched:
        if s["kind"] != "point":
            continue
        sel = (ts >= s["record_start"] + 0.15) & (ts <= s["record_end"] - 0.05)
        amp, lag, _ = fit_point(ts[sel] - s["start"], real[sel], s["freq"])
        truth[(s["freq"], s["amp"])] = (amp, wrap180(lag + (180 if SIGN < 0 else 0)))
    print(f"batch {batch}: video and schedule written", flush=True)

# truth calibration (same rule as the analysis): remove the constant delay seen on slow points
slow = [(f, l) for (f, a), (amp, l) in truth.items() if 2 * math.pi * f * a <= SLOW_DPS]
fs = np.array([f for f, _ in slow]); ls = np.array([l for _, l in slow])
delay_true = float(np.sum(fs * ls) / (360 * np.sum(fs ** 2)))

# Run the analysis in-process (a child process gets killed when this test runs as a Windows background task)
import io, contextlib, runpy, types
buf = io.StringIO()
saved_argv, sys.argv = sys.argv, ["analyze_sweep.py", *args, "--tip", "pink", "--pivot", "green", "--out", OUT]
code = 0
try:
    with contextlib.redirect_stdout(buf):
        runpy.run_path(os.path.join(HERE, "analyze_sweep.py"), run_name="__main__")
except SystemExit as e:
    code = e.code
sys.argv = saved_argv
r = types.SimpleNamespace(stdout=buf.getvalue())
print(r.stdout); print("analysis exit:", code)
check_syncs = r.stdout.count("sync jumps found: 2")
if code not in (0, None):
    sys.exit("analysis failed")

res = {(float(x["freq_hz"]), float(x["amp_cmd_deg"])): x for x in csv.DictReader(open(os.path.join(OUT, "sweep_results.csv")))}
fails = []
def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail else ""))
    if not ok: fails.append(name)

check("both sync jumps found in all 3 videos", check_syncs == 3, f"{check_syncs}/3")
check("all 99 points measured", len(res) == 99, len(res))
k_line = [l for l in r.stdout.splitlines() if l.startswith("Calibration")][0]
k_est = float(k_line.split("=")[1].split()[0])
check("real-degree scale recovered (0.75)", abs(k_est - K_TRUE) < 0.02, k_est)
check("mounting direction detected", "opposite" in k_line)
ratio_err, lag_err = [], []
for key, (amp_t, lag_t) in truth.items():
    x = res[key]
    ratio_t = amp_t / (K_TRUE * key[1])
    ratio_err.append(abs(float(x["tracking_ratio"]) - ratio_t))
    if ratio_t > 0.3:
        lag_err.append(abs(wrap180(float(x["lag_rel_deg"]) - wrap180(lag_t - 360 * key[0] * delay_true))))
check("tracking ratio matches truth within 0.03 at every point", max(ratio_err) < 0.03, f"max error {max(ratio_err):.3f}")
check("relative phase lag matches truth within 6 deg (where ratio > 0.3)", max(lag_err) < 6, f"max error {max(lag_err):.1f} deg")
low = res[(0.1, 30.0)]; high = res[(5.0, 90.0)]
check("slow point tracks (ratio ~1)", abs(float(low["tracking_ratio"]) - 1) < 0.03, low["tracking_ratio"])
expected_high = SPEED_REAL / (2 * math.pi * 5.0) / (K_TRUE * 90)   # rate-limited triangle-ish wave, rough
check("fast wide point attenuated by the speed limit", float(high["tracking_ratio"]) < 0.4, high["tracking_ratio"])
for png in ("sweep_heatmaps.png", "sweep_lines.png"):
    check(f"{png} written", os.path.getsize(os.path.join(OUT, png)) > 20000)
print("\nRESULT:", "ALL PASSED" if not fails else f"{len(fails)} FAILED: {fails}")
