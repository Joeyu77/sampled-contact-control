"""Plot independently simulated growth rates from validation.csv."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--results", type=Path, default=Path(__file__).resolve().parent / "results")
folder = parser.parse_args().results
with (folder / "validation.csv").open() as stream:
    data = {(r["mode"], int(r["damping_Ns_m"]), r["pattern"]): float(r["rho_per_sample"])
            for r in csv.DictReader(stream) if np.isclose(float(r["physics_step_s"]), 0.0005)}

fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), constrained_layout=True, sharey=True)
for ax, mode, title in zip(axes, ("impedance", "admittance"),
                           ("Impedance  |  40 kN/m", "Admittance  |  21.75 kN/m")):
    for b, offset, color in [(40, -0.17, "#b84929"), (44, 0.17, "#14656e")]:
        patterns = ["alternating", "clustered", "long_burst", "all_stale"]
        growth = [np.log(data[mode, b, p])/0.008 for p in patterns]
        ax.bar(np.arange(4)+offset, growth, 0.32, color=color, label=f"B = {b} N·s/m")
    ax.axhline(0, color="#253443", lw=1)
    ax.set_xticks(range(4), ["01 × 4", "0⁴1⁴", "0⁸1⁸", "All stale"])
    ax.set_title(title)
    ax.grid(axis="y", alpha=0.22)
    ax.set_axisbelow(True)
    ax.set_xlabel("Repeating force-sample age pattern")
axes[0].set_ylabel("Local exponential growth rate (1/s)")
axes[1].legend(frameon=False)
fig.suptitle("UR16e contact response to measurement timing", fontsize=15)
fig.savefig(folder / "delay-order.png", dpi=165)
