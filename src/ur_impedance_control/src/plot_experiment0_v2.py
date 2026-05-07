"""
Experiment 0: Sensor Zeroing Protocol Validation
IEEE figure generator v4

Changes from v3:
  - No numerical annotations on bars or plots
  - Legends repositioned to avoid covering data
  - Subfigure (a)(b)(c) labels removed
  - LaTeX escape bug fixed (no raw \& in titles)
  - Legend text simplified
  - Fig1: single shared legend placed outside axes
  - Fig2: legend moved to lower area, no overlap

Run from the folder containing sensor_zeroing_data.csv:
    python3 plot_experiment0_ieee.py
"""

import pandas as pd
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
from scipy.stats import norm
import warnings
warnings.filterwarnings("ignore")

# ── Style ──────────────────────────────────────────────────────────────────────
matplotlib.rcParams.update({
    "font.family":          "Liberation Serif",
    "mathtext.fontset":     "stix",
    "font.size":            8,
    "axes.titlesize":       8,
    "axes.labelsize":       8,
    "xtick.labelsize":      7,
    "ytick.labelsize":      7,
    "legend.fontsize":      7,
    "axes.linewidth":       0.6,
    "lines.linewidth":      0.8,
    "patch.linewidth":      0.5,
    "xtick.major.width":    0.6,
    "ytick.major.width":    0.6,
    "xtick.major.size":     3,
    "ytick.major.size":     3,
    "axes.spines.top":      False,
    "axes.spines.right":    False,
    "axes.grid":            True,
    "grid.linewidth":       0.35,
    "grid.alpha":           0.45,
    "grid.color":           "#AAAAAA",
    "figure.dpi":           200,
    "savefig.dpi":          300,
    "pdf.fonttype":         42,
    "ps.fonttype":          42,
    "legend.framealpha":    0.9,
    "legend.edgecolor":     "#CCCCCC",
    "legend.handlelength":  1.5,
})

C_PRE    = "#B03A2E"
C_POST   = "#1F618D"
C_ZERO   = "#888888"
C_P2P    = "#5B9BD5"
C_DZ     = "#C46B00"
POSE_COL = {"A": "#2E7D32", "B": "#E65100", "C": "#6A1B9A"}

poses = ["A", "B", "C"]
POSE_TITLE = {
    "A": "Pose A — Upright Configuration",
    "B": "Pose B — Mid-Tilt Configuration",
    "C": "Pose C — Extended Configuration",
}
POSE_SHORT = {"A": "Pose A", "B": "Pose B", "C": "Pose C"}

# ── Load & stats ───────────────────────────────────────────────────────────────
df = pd.read_csv("sensor_zeroing_data.csv")
df.columns = df.columns.str.strip()
print(f"[INFO] Loaded {len(df)} rows")

stats = {}
for p in poses:
    pre  = df[(df["pose"] == p) & (df["phase"] == "pre_zero")]["Fz"].values
    post = df[(df["pose"] == p) & (df["phase"] == "post_zero")]["Fz"].values
    p2p  = float(post.max() - post.min())
    dz   = max(2.0, p2p * 2.0)
    stats[p] = dict(
        pre_mean=pre.mean(),   pre_std=pre.std(),
        pre_min=pre.min(),     pre_max=pre.max(),
        post_mean=post.mean(), post_std=post.std(),
        post_min=post.min(),   post_max=post.max(),
        post_p2p=p2p,          deadzone=dz,
    )

print(f"\n{'Pose':<5} {'Pre mu':>8} {'Pre sd':>7} {'Post mu':>8} {'Post sd':>8} {'P2P':>7} {'Deadzone':>9}")
print("-"*60)
for p in poses:
    s = stats[p]
    print(f"{p:<5} {s['pre_mean']:>8.4f} {s['pre_std']:>7.4f} "
          f"{s['post_mean']:>8.4f} {s['post_std']:>8.4f} "
          f"{s['post_p2p']:>7.4f} {s['deadzone']:>9.4f} N")
print()

# ══════════════════════════════════════════════════════════════════════════════
# FIGURE 1 — Fz Time-Series
# Fix: shared legend placed BELOW the figure, outside all axes
# ══════════════════════════════════════════════════════════════════════════════
fig1, axes1 = plt.subplots(3, 1, figsize=(7.16, 6.8))
fig1.suptitle(
    r"Experiment 0: $F_z$ Time-Series — Pre-Zero vs. Post-Zero",
    fontsize=9, fontweight="bold", y=1.002
)

for i, (ax, pose) in enumerate(zip(axes1, poses)):
    s    = stats[pose]
    pre  = df[(df["pose"] == pose) & (df["phase"] == "pre_zero")].reset_index(drop=True)
    post = df[(df["pose"] == pose) & (df["phase"] == "post_zero")].reset_index(drop=True)
    t_pre  = pre["timestamp_ms"].values / 1000.0
    t_post = post["timestamp_ms"].values / 1000.0

    ln1, = ax.plot(t_pre,  pre["Fz"].values,  color=C_PRE,  lw=0.7, alpha=0.85)
    ln2, = ax.plot(t_post, post["Fz"].values, color=C_POST, lw=0.7, alpha=0.85)

    # Mean reference lines only — no text annotations on plot
    ax.axhline(s["pre_mean"],  color=C_PRE,  lw=1.1, ls="-.", alpha=0.6, zorder=2)
    ax.axhline(s["post_mean"], color=C_POST, lw=1.1, ls="-.", alpha=0.6, zorder=2)
    ax.axhline(0, color=C_ZERO, lw=0.6, ls="--", alpha=0.55, zorder=1)

    ax.set_ylabel(r"$F_z$ (N)", labelpad=3)
    ax.set_title(POSE_TITLE[pose], fontsize=8, pad=3)
    ax.set_xlim(left=0)
    ax.yaxis.set_major_locator(ticker.MaxNLocator(nbins=5, prune="both"))

    y_lo = min(s["pre_min"], s["post_min"]) - 0.8
    y_hi = max(s["pre_max"], s["post_max"]) + 0.5
    ax.set_ylim(y_lo, y_hi)

    if i < 2:
        ax.set_xticklabels([])
    else:
        ax.set_xlabel("Time (s)", labelpad=3)

# Single shared legend placed BELOW all subplots — does not cover any data
fig1.legend(
    handles=[
        plt.Line2D([0], [0], color=C_PRE,  lw=1.2, label="Pre-zero (payload bias)"),
        plt.Line2D([0], [0], color=C_POST, lw=1.2, label="Post-zero (noise floor)"),
        plt.Line2D([0], [0], color=C_PRE,  lw=1.1, ls="-.", alpha=0.7, label="Mean (pre-zero)"),
        plt.Line2D([0], [0], color=C_POST, lw=1.1, ls="-.", alpha=0.7, label="Mean (post-zero)"),
        plt.Line2D([0], [0], color=C_ZERO, lw=0.8, ls="--", alpha=0.7, label="Zero reference"),
    ],
    loc="lower center",
    bbox_to_anchor=(0.5, -0.06),
    ncol=3,
    framealpha=0.9,
    fontsize=7,
)

fig1.tight_layout(rect=[0, 0.05, 1, 1], h_pad=0.5)
fig1.savefig("exp0_fig1_timeseries.pdf", bbox_inches="tight")
fig1.savefig("exp0_fig1_timeseries.png", bbox_inches="tight")
print("[SAVED] Fig 1")

# ══════════════════════════════════════════════════════════════════════════════
# FIGURE 2 — Noise Distribution
# Fix: legend moved to bottom-right (below the bell curve tail), no overlap
#      deadzone lines labeled only once via shared legend outside
# ══════════════════════════════════════════════════════════════════════════════
fig2, axes2 = plt.subplots(1, 3, figsize=(7.16, 3.0))
fig2.suptitle(
    r"Experiment 0: Post-Zero $F_z$ Noise Distribution",
    fontsize=9, fontweight="bold"
)

legend_handles = []
for ax, pose in zip(axes2, poses):
    s    = stats[pose]
    post = df[(df["pose"] == pose) & (df["phase"] == "post_zero")]["Fz"].values
    col  = POSE_COL[pose]
    mu, sigma = s["post_mean"], s["post_std"]
    dz_half   = s["deadzone"] / 2.0

    ax.hist(post, bins=40, density=True,
            color=col, alpha=0.55, edgecolor="white", lw=0.15)

    x_fit = np.linspace(post.min() - 0.05, post.max() + 0.05, 500)
    gauss_line, = ax.plot(x_fit, norm.pdf(x_fit, mu, sigma),
                          color="black", lw=1.3)

    # ±1sigma band
    ax.axvspan(mu - sigma, mu + sigma,
               alpha=0.18, color=col, zorder=0)

    # Deadzone vertical lines
    dz_line  = ax.axvline( dz_half, color=C_DZ, lw=1.1, ls="--", alpha=0.9)
    ax.axvline(-dz_half, color=C_DZ, lw=1.1, ls="--", alpha=0.9)

    # Zero reference
    ax.axvline(0, color=C_ZERO, lw=0.7, ls=":", alpha=0.75)

    # Compact per-panel annotation (text only, no numbers blocking histogram)
    ax.set_title(POSE_SHORT[pose], fontsize=8)
    ax.set_xlabel(r"$F_z$ (N)", labelpad=2)
    if pose == "A":
        ax.set_ylabel("Probability Density", labelpad=2)
    ax.yaxis.set_major_locator(ticker.MaxNLocator(nbins=4, prune="both"))

    # Per-panel stats text — placed in lower-left corner (away from histogram peak)
    ax.text(0.03, 0.06,
            fr"$\mu$={mu:.3f} N" + "\n" + fr"$\sigma$={sigma:.3f} N",
            transform=ax.transAxes,
            fontsize=6.5, va="bottom",
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#CCCCCC", lw=0.5))

# Shared legend below figure
fig2.legend(
    handles=[
        plt.Rectangle((0, 0), 1, 1, color="grey", alpha=0.45, label="Histogram"),
        plt.Line2D([0], [0], color="black", lw=1.3, label=r"Gaussian fit $\mathcal{N}(\mu,\sigma)$"),
        plt.Rectangle((0, 0), 1, 1, color="grey", alpha=0.18, label=r"$\pm1\sigma$ band"),
        plt.Line2D([0], [0], color=C_DZ, lw=1.1, ls="--", label=r"$\pm$Deadzone $F_{th}$"),
        plt.Line2D([0], [0], color=C_ZERO, lw=0.8, ls=":", label="Zero reference"),
    ],
    loc="lower center",
    bbox_to_anchor=(0.5, -0.14),
    ncol=5,
    framealpha=0.9,
    fontsize=7,
)

fig2.tight_layout(rect=[0, 0.08, 1, 1], w_pad=1.0)
fig2.savefig("exp0_fig2_noise_dist.pdf", bbox_inches="tight")
fig2.savefig("exp0_fig2_noise_dist.png", bbox_inches="tight")
print("[SAVED] Fig 2")

# ══════════════════════════════════════════════════════════════════════════════
# FIGURE 3 — Summary Bar Chart
# Fix: no numerical annotations on bars, no (a)(b)(c) prefix, fixed LaTeX bug
# ══════════════════════════════════════════════════════════════════════════════
fig3, axes3 = plt.subplots(1, 3, figsize=(7.16, 3.2))
fig3.suptitle(
    "Experiment 0: Zeroing Effectiveness Summary",
    fontsize=9, fontweight="bold"
)

bar_cols = [POSE_COL[p] for p in poses]
x_idx    = np.arange(len(poses))

# Panel 1: Pre-zero bias
ax = axes3[0]
pre_means = [stats[p]["pre_mean"] for p in poses]
pre_stds  = [stats[p]["pre_std"]  for p in poses]
ax.bar(poses, pre_means, yerr=pre_stds, capsize=3.5,
       color=bar_cols, edgecolor="black", lw=0.6, width=0.5,
       error_kw={"lw": 0.9, "capthick": 0.9, "ecolor": "black"})
ax.axhline(0, color=C_ZERO, lw=0.7, ls="--", zorder=0)
ax.set_title(r"Pre-Zero $F_z$ Bias", fontsize=8)
ax.set_ylabel(r"$F_z$ (N)", labelpad=2)
ax.set_xlabel("Pose", labelpad=2)
ax.set_ylim(0, 8.0)
ax.yaxis.set_major_locator(ticker.MultipleLocator(2))

# Panel 2: Post-zero residual
ax = axes3[1]
post_means = [stats[p]["post_mean"] for p in poses]
post_stds  = [stats[p]["post_std"]  for p in poses]
ax.bar(poses, post_means, yerr=post_stds, capsize=3.5,
       color=bar_cols, edgecolor="black", lw=0.6, width=0.5,
       error_kw={"lw": 0.9, "capthick": 0.9, "ecolor": "black"})
ax.axhline(0, color=C_ZERO, lw=0.7, ls="--", zorder=0)
ax.set_title(r"Post-Zero Residual $F_z$  (mean $\pm$ std)", fontsize=8)
ax.set_ylabel(r"$F_z$ (N)", labelpad=2)
ax.set_xlabel("Pose", labelpad=2)
ax.set_ylim(-0.7, 0.55)
ax.yaxis.set_major_locator(ticker.MultipleLocator(0.2))

# Panel 3: Noise + deadzone
ax = axes3[2]
p2p_vals  = [stats[p]["post_p2p"] for p in poses]
deadzones = [stats[p]["deadzone"]  for p in poses]
w = 0.30
r1 = ax.bar(x_idx - w/2, p2p_vals,  w,
            color=C_P2P, edgecolor="black", lw=0.6,
            label="Peak-to-Peak Noise")
r2 = ax.bar(x_idx + w/2, deadzones, w,
            color=C_DZ,  edgecolor="black", lw=0.6,
            label=r"Recommended Deadzone $F_{th}$")
ax.set_title(r"Noise Floor and Deadzone $F_{th}$", fontsize=8)
ax.set_ylabel("Force (N)", labelpad=2)
ax.set_xlabel("Pose", labelpad=2)
ax.set_xticks(x_idx)
ax.set_xticklabels(poses)
ax.set_ylim(0, 5.5)
ax.yaxis.set_major_locator(ticker.MultipleLocator(1))
ax.legend(loc="upper left", fontsize=7)

fig3.tight_layout(rect=[0, 0, 1, 1], w_pad=1.2)
fig3.savefig("exp0_fig3_summary.pdf", bbox_inches="tight")
fig3.savefig("exp0_fig3_summary.png", bbox_inches="tight")
print("[SAVED] Fig 3")

print("\nDone. All 3 IEEE figures saved.")
print("  exp0_fig1_timeseries.pdf/.png")
print("  exp0_fig2_noise_dist.pdf/.png")
print("  exp0_fig3_summary.pdf/.png")

#cd /home/cartin/artc_robotics_ws/src/ur_impedance_control/build
#python3 ../src/plot_experiment0_v2.py