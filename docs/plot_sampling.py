"""Sampling-time statistics of the three inputs of async_fusion, to motivate an asynchronous
(event-driven) filter instead of a fixed-step one. Panels: A driver dt histogram, B driver dt
along the recording, C deviation from the nominal period for all inputs.

All times are the source stamps written by the agents on the robot (payload.timestamp, same
Raspberry Pi clock for driver, calibrated_imu and htc, 1 ms resolution), so the relative
phase between topics is meaningful and network delays do not enter.

Input: a JSONL replay of a recording, made with `mads echo --jsonl` while `mads play` runs
(non-JSON lines are skipped).

Usage:  python plot_sampling.py inputs.jsonl   ->  sampling_jitter.png next to this script
"""
import json
import sys
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

BLUE, ORANGE, AQUA, YELLOW, MAGENTA = "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"
INK, MUTED, GRID = "#1f2328", "#5b6470", "#e6e8eb"
TOPICS = {"driver": BLUE, "calibrated_imu": ORANGE, "htc": AQUA}
NOMINAL = {"driver": 8.0, "calibrated_imu": 20.0, "htc": 100.0}  # ms
RNG = np.random.default_rng(0)


def load(path):
    ts = {k: [] for k in TOPICS}
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            if m.get("topic") not in ts:
                continue
            d = m["payload"]["timestamp"]["$date"]
            ts[m["topic"]].append(datetime.strptime(d, "%Y-%m-%dT%H:%M:%S.%f%z").timestamp())
    return {k: np.array(v) for k, v in ts.items()}


def block_bootstrap_ci(x, stat=np.mean, block=200, n=2000):
    """95% CI of stat(x) with a moving-block bootstrap (dt samples are autocorrelated)."""
    nb = int(np.ceil(len(x) / block))
    starts = RNG.integers(0, len(x) - block, size=(n, nb))
    reps = [stat(np.concatenate([x[s:s + block] for s in row])[:len(x)]) for row in starts]
    return np.percentile(reps, [2.5, 97.5])


def style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", fontsize=11, color=INK, fontweight="bold")
    ax.set_xlabel(xlabel, color=MUTED)
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#c4c9cf")
    ax.tick_params(colors=MUTED)


ts = load(sys.argv[1])
t0 = min(v[0] for v in ts.values())
dt = {k: np.diff(v) * 1e3 for k, v in ts.items()}
drv = dt["driver"]
summary = {}
for k, d in dt.items():
    lo, hi = block_bootstrap_ci(d)
    summary[k] = dict(n=len(d), mean=d.mean(), sd=d.std(ddof=1), lo=lo, hi=hi,
                      cv=d.std(ddof=1) / d.mean(), off=np.mean(np.round(d) != NOMINAL[k]))
    print(f"{k:15s} n={len(d):5d} mean={d.mean():8.3f} ms  95% CI [{lo:.3f}, {hi:.3f}]  "
          f"sd={summary[k]['sd']:.3f}  CV={summary[k]['cv']:.3%}  "
          f"off-nominal={summary[k]['off']:.1%}  min={d.min():.0f} max={d.max():.0f}")

fig = plt.figure(figsize=(13, 9.5))
gs = fig.add_gridspec(2, 2)
axs = {"A": fig.add_subplot(gs[0, 0]), "B": fig.add_subplot(gs[0, 1]),
       "C": fig.add_subplot(gs[1, :])}
fig.suptitle("Sampling times of the async_fusion inputs: incommensurate rates and a jittering IMU", fontsize=13, color=INK, x=0.01, ha="left")
fig.text(0.01, 0.945, f"Source stamps on the robot (1 ms resolution), recording of "
         f"{ts['driver'][-1] - ts['driver'][0]:.0f} s. 95% CIs by moving-block bootstrap "
         "(2000 resamples, blocks of 200).", fontsize=9.5, color=MUTED)

# ---- A. driver dt histogram -------------------------------------------------
ax = axs["A"]
irregular = int(np.sum((np.round(drv) <= 7) | (np.round(drv) >= 10)))
vals, counts = np.unique(np.round(drv).astype(int), return_counts=True)
ax.bar(vals, counts, width=0.8, color=BLUE, edgecolor="white", linewidth=2)
ax.set_yscale("log")
for v, c in zip(vals, counts):
    ax.text(v, c * 1.25, f"{c}", ha="center", fontsize=9, color=INK)
s = summary["driver"]
ax.text(0.98, 0.95,
        f"n = {s['n']} intervals\n"
        f"mean = {s['mean']:.3f} ms  (95% CI {s['lo']:.3f} to {s['hi']:.3f})\n"
        f"rate = {1e3 / s['mean']:.1f} Hz, not the nominal 125 Hz\n"
        f"sd = {s['sd']:.2f} ms,  range {drv.min():.0f} to {drv.max():.0f} ms\n"
        f"8/9 ms mix = 1 ms rounding of the {s['mean']:.3f} ms period\n"
        f"(expected share of 9 ms: {s['mean'] - 8:.1%}, observed {np.mean(np.round(drv) == 9):.1%})\n"
        f"irregular steps (<= 7 or >= 10 ms): {irregular} ({irregular / len(drv):.2%})",
        transform=ax.transAxes, ha="right", va="top", fontsize=9.5, color=INK,
        bbox=dict(facecolor="white", edgecolor=GRID, boxstyle="round,pad=0.4"))
ax.set_ylim(0.6, counts.max() * 3000)
ax.set_xticks(vals)
style(ax, "A. driver: distribution of the step dt", "dt between consecutive driver messages [ms]",
      "count (log scale)")

# ---- B. driver dt over time -------------------------------------------------
ax = axs["B"]
tt = ts["driver"][1:] - t0
jit = RNG.uniform(-0.15, 0.15, len(drv))  # vertical jitter so the 1 ms levels are readable
ax.scatter(tt, drv + jit, s=4, color=BLUE, alpha=0.35, linewidths=0, label="single step")
w = 125  # about 1 s
roll = np.convolve(drv, np.ones(w) / w, mode="valid")
ax.plot(tt[w - 1:], roll, color=INK, lw=1.6, label="1 s moving mean")
ax.axhline(8.0, color=MUTED, ls=":", lw=1, label="nominal 8 ms")
big = drv >= 10
ax.scatter(tt[big], drv[big], s=36, facecolor="none", edgecolor=MAGENTA, lw=1.5,
           label=f"dt >= 10 ms ({big.sum()}), late steps")
ax.legend(loc="upper right", fontsize=9, frameon=False, markerscale=1.5)
ax.set_ylim(5.5, 15.5)
style(ax, "B. driver: step dt along the recording", "time [s]", "dt [ms]")

# ---- C. deviation from the nominal period, all inputs ---------------------------
ax = axs["C"]
lo_, hi_ = -8, 7
x = np.arange(lo_, hi_ + 1)
for j, (k, c) in enumerate(TOPICS.items()):
    dev = np.round(dt[k] - NOMINAL[k]).astype(int)
    frac = np.array([np.mean(dev == v) for v in x])
    s_ = summary[k]
    ax.bar(x + (j - 1) * 0.28, np.where(frac > 0, frac, np.nan), width=0.28, color=c,
           edgecolor="white", linewidth=1,
           label=f"{k}: nominal {NOMINAL[k]:.0f} ms, mean {s_['mean']:.3f} ms, "
                 f"sd {s_['sd']:.2f} ms, {dt[k].min():.0f} to {dt[k].max():.0f} ms")
ax.set_yscale("log")
ax.set_ylim(5e-5, 60)
ax.set_xticks(x)
ax.legend(loc="upper left", fontsize=8.5, frameon=False)
imu = dt["calibrated_imu"]
ax.text(0.98, 0.97,
        f"IMU: {np.mean(np.abs(imu - 20) >= 2):.0%} of the samples are >= 2 ms off,\n"
        f"worst {np.max(np.abs(imu - 20)) / 20:.0%} of the period: a fixed 20 ms step\n"
        "would integrate the gyro over the wrong interval\n"
        f"period ratio IMU/driver = {summary['calibrated_imu']['mean'] / summary['driver']['mean']:.3f}, "
        f"HTC/driver = {summary['htc']['mean'] / summary['driver']['mean']:.2f}:\n"
        "not integers, so no fixed multiple of the driver step fits the other inputs",
        transform=ax.transAxes, ha="right", va="top", fontsize=9, color=INK,
        bbox=dict(facecolor="white", edgecolor=GRID, boxstyle="round,pad=0.4"))
style(ax, "C. all inputs: deviation of dt from the nominal period",
      "dt - nominal period [ms]", "fraction of intervals (log scale)")

fig.tight_layout(rect=(0, 0, 1, 0.94))
out = Path(__file__).with_name("sampling_jitter.png")
fig.savefig(out, dpi=150)
print("saved", out)
