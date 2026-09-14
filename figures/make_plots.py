"""Generate the data figures for the paper. All values are measured on the robot."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Palatino Linotype", "Palatino", "DejaVu Serif"],
    "font.size": 9,
    "axes.linewidth": 0.8,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "grid.linewidth": 0.5,
    "legend.frameon": False,
    "figure.dpi": 300,
})

OUT = "."

# ---------------------------------------------------------------- Figure 4
# Open-loop lateral drift, two independent test series, against the closed-loop band.
d = np.array([1.0, 3.0, 5.0])
a = np.array([40.0, 360.0, 890.0])      # series A, mm
b = np.array([160.0, 780.0, 1740.0])    # series B, mm

fig, ax = plt.subplots(figsize=(3.5, 2.7))
ax.plot(d, b, "o-", color="0.15", lw=1.2, ms=4.5, label="Open loop, trial 2")
ax.plot(d, a, "s--", color="0.45", lw=1.2, ms=4.0, label="Open loop, trial 1")
ax.axhspan(-33, 33, color="0.75", alpha=0.55, zorder=0)
ax.axhline(0, color="0.3", lw=0.6)
ax.text(5.05, 90, "closed loop\n$\\pm$33 mm", fontsize=7.5, va="bottom", ha="right", color="0.25")
ax.set_xlabel("Distance travelled (m)")
ax.set_ylabel("Lateral drift (mm)")
ax.set_xlim(0, 5.4)
ax.set_ylim(-120, 1850)
ax.legend(loc="upper left", fontsize=7.5)
fig.tight_layout(pad=0.4)
fig.savefig(f"{OUT}/fig4_drift.png", bbox_inches="tight")
plt.close(fig)

# ---------------------------------------------------------------- Figure 5
# Cross-track error envelope: near sampling band (diverging) vs lookahead band (bounded).
near_s = np.array([270, 700, 1150, 1550, 1950])
near_e = np.array([-30, 52, -67, 122, -138])

look_s = np.array([201, 596, 958, 1301, 1697, 2037, 2494, 2874, 3270, 3687, 4160])
look_e = np.array([-56, 58, -41, 41, -47, 48, -48, 44, -52, 57, -49])

fig, ax = plt.subplots(figsize=(6.1, 2.7))
ax.plot(near_s, near_e, "o-", color="0.15", lw=1.2, ms=4.5,
        label="Near band (0.35$-$0.85)\n$K_p$ = 0.15")
ax.plot(look_s, look_e, "^--", color="0.5", lw=1.1, ms=4.0,
        label="Lookahead band (0.15$-$0.45)\n$K_p$ = 0.10")
ax.axhline(0, color="0.3", lw=0.6)
ax.set_xlabel("Distance travelled (mm)")
ax.set_ylabel("Cross-track error at reversal (px)")
ax.set_ylim(-165, 165)
# legend outside the axes: inside it overlapped the data near 2000 mm
ax.legend(loc="center left", bbox_to_anchor=(1.02, 0.5), fontsize=7.5,
          handlelength=2.2, labelspacing=1.0)
fig.tight_layout(pad=0.4)
fig.savefig(f"{OUT}/fig5_oscillation.png", bbox_inches="tight")
plt.close(fig)

# ---------------------------------------------------------------- Figure 6
# Pick cycle time against number of visual refinement iterations.
# Loaded from the trial log so the figure cannot drift from the data.
import csv, os
rows = list(csv.DictReader(open(os.path.join("..", "data", "trials.csv"), encoding="utf8")))
succ = [r for r in rows if r["success"].strip().lower() == "yes" and int(r["iterations"]) > 0]
it = np.array([int(r["iterations"]) for r in succ], float)
tt = np.array([float(r["seconds"]) for r in succ], float)
print("figure 6: %d successful picks" % len(succ))

m, c = np.polyfit(it, tt, 1)
pred = m * it + c
r2 = 1.0 - np.sum((tt - pred) ** 2) / np.sum((tt - tt.mean()) ** 2)

fig, ax = plt.subplots(figsize=(3.5, 2.7))
xs = np.linspace(1.6, 8.4, 50)
ax.plot(xs, m * xs + c, "-", color="0.55", lw=1.1)
ax.plot(it, tt, "o", color="0.15", ms=5, mfc="white", mew=1.1)
ax.set_xlabel("Visual refinement iterations")
ax.set_ylabel("Pick cycle time (s)")
ax.set_xlim(1.5, 8.5)
ax.set_ylim(13, 34)
ax.text(0.05, 0.93,
        f"$t = {c:.1f} + {m:.2f}n$\n$R^2 = {r2:.2f}$",
        transform=ax.transAxes, fontsize=8, va="top")
fig.tight_layout(pad=0.4)
fig.savefig(f"{OUT}/fig6_cycletime.png", bbox_inches="tight")
plt.close(fig)

print(f"fit: t = {c:.2f} + {m:.3f} n     R2 = {r2:.4f}     n = {len(it)}")
print("wrote fig4_drift.png, fig5_oscillation.png, fig6_cycletime.png")
