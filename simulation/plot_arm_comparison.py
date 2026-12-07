"""Render the model-transfer and free-space results from their data tables."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--reference-dir", type=Path, default=root/"matlab/results")
parser.add_argument("--output", type=Path, default=root/"simulation/results/arm-comparison.png")
args = parser.parse_args()
with (args.reference_dir/"arm_transfer.csv").open() as f:
    transfer = list(csv.DictReader(f))
with (args.reference_dir/"age_damping.csv").open() as f:
    gains = list(csv.DictReader(f))

fig, (left,right) = plt.subplots(1,2,figsize=(10,3.8),layout="constrained")
arms = ["ur5e","ur10e","ur16e"]
for policy,label,color,marker in [("fixed40","Fixed 40","#bc552f","o"),
                                 ("robust_scheduled","Age-scheduled","#176762","s")]:
    values = {r["robot"]:float(r["worst_rho_12"]) for r in transfer
              if r["mode"]=="impedance" and r["policy"]==policy}
    left.plot(range(3),[values[a] for a in arms],marker=marker,color=color,label=label,lw=2)
left.axhline(1,ls="--",color="#394650",lw=1)
left.set(xticks=range(3),xticklabels=[a.upper()[:-1]+"e" for a in arms],
         ylabel="Worst growth factor per sample",title="Contact stability across robot models")
left.legend(frameon=False)
for policy,label,offset,color in [("robust_fixed","Fixed 68",-.18,"#465d75"),
                                  ("robust_scheduled","Age-scheduled",.18,"#176762")]:
    r=next(r for r in gains if r["policy"]==policy and r["mode"]=="impedance")
    right.bar(np.arange(3)+offset,[float(r[k])*1000 for k in
              ("fresh_t90_s","alternating_t90_s","stale_t90_s")],width=.34,label=label,color=color)
right.set(xticks=range(3),xticklabels=["Fresh","Alternating","Stale"],
          ylabel="Time to 90% displacement (ms)",title="UR16e free-space response")
right.legend(frameon=False)
for ax in (left,right):
    ax.spines[["top","right"]].set_visible(False)
    ax.set_axisbelow(True); ax.grid(axis="y",alpha=.18)
fig.suptitle("Impedance control  ·  8 ms sampling",fontsize=15)
fig.savefig(args.output,dpi=170)
