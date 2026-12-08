"""Plot numerical lower and upper bounds at identical plant and controller settings."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--reference-dir",type=Path,default=root/"matlab/results")
parser.add_argument("--output",type=Path,default=root/"simulation/results/parameter-bounds.png")
args=parser.parse_args()
with (args.reference_dir/"parameter_grid.csv").open() as stream:
    rows=[r for r in csv.DictReader(stream) if float(r["dt_s"])==.008 and float(r["K_N_m"])==200
          and float(r["zeta_fresh"])==1 and float(r["stale_ratio"])==1]
fig,axes=plt.subplots(1,2,figsize=(10,4.1),layout="constrained",sharey=True)
for ax,mode in zip(axes,("impedance","admittance")):
    for shift,ke,color in [(-.17,1000,"#247268"),(0,8000,"#395b94"),(.17,24000,"#b6532a")]:
        series=sorted((r for r in rows if r["mode"]==mode and float(r["environment_N_m"])==ke),
                      key=lambda r:float(r["virtual_kg"]))
        x=np.arange(3)+shift
        lo=np.array([float(r["rho_lower"]) for r in series])
        hi=np.array([float(r["rho_upper"]) for r in series])
        ax.vlines(x,lo,hi,colors=color,lw=2)
        ax.scatter(x,lo,marker="_",s=60,color=color)
        ax.scatter(x,hi,marker="o",s=27,color=color,label=f"{ke/1000:g} kN/m")
    ax.axhline(1,color="#303030",ls="--",lw=1)
    ax.set(xticks=range(3),xticklabels=["0.5","1.0","1.5"],xlabel="Virtual / physical mass",title=mode.capitalize())
    ax.spines[["top","right"]].set_visible(False)
    ax.grid(axis="y",alpha=.16)
axes[0].set_ylabel("Growth-factor bounds per sample")
axes[1].legend(frameon=False,title="Contact stiffness")
fig.suptitle("Contact stability with current or one-sample-old force feedback")
fig.savefig(args.output,dpi=165)
