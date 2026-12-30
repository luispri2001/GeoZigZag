"""Recreate the evidence and performance panels from the paired replay."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).parent
TEAL, ORANGE, GRAY = "#00796b", "#bb4b27", "#465873"
plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                     "axes.titlelocation": "left", "font.size": 10})


def funnel():
    data = pd.read_csv(HERE/"rows.csv").query("direction==1")
    fig, (a,b) = plt.subplots(1,2,figsize=(11,4),layout="constrained")
    names = ["Raw", "Range", "Plane", "Narrow", "Angular", "Unmasked", "Axial", "Strip"]
    values = data[[x.lower()+"_ground" for x in names]].sum()
    bars = a.barh(names, values, color=[GRAY]*4+[ORANGE]*4)
    a.bar_label(bars, padding=4)
    a.set(xlim=(0,395), xlabel="Returns in the far evaluation band", title="A   Where soil evidence disappears")
    a.invert_yaxis()
    e = pd.read_csv(HERE/"endpoints.csv").query("direction==1 and final==1")
    for label, x, color in [("L0", e.l0_error, GRAY),("Old support", e.old_support_error, ORANGE),
                            ("Recovered support",e.support_error,TEAL)]:
        b.step(np.sort(x.abs()),np.arange(1,len(x)+1)/len(x),where="post",label=label,color=color,lw=2)
    b.axvline(.25,ls=":",color="black")
    b.set(xlabel="Absolute error vs last stem (m)", ylabel="Fraction of 87 row ends",
          title="B   Locating visible crop",xlim=(0,None),ylim=(0,1.04))
    b.legend(frameon=False, loc="lower right")
    fig.savefig(HERE/"funnel.png",dpi=160)
    plt.close(fig)


def temporal():
    x = pd.read_csv(HERE/"endpoints.csv")
    f = x[x.run.str.endswith("auto11") & (x.direction==1)]
    fig, (a,b) = plt.subplots(1,2,figsize=(11,4),layout="constrained")
    for j,g in f.groupby("row"):
        a.plot(g.view,g.support,label=f"Row {j+1}", color=[TEAL,ORANGE,GRAY][j])
    for n in (14,28):
        a.axvline(n,color="#768089",ls=":")
    a.set(xlabel="View index (one-based)",ylabel="Survey coordinate (m)",
          title="A   D11   |   Crop support advances")
    a.legend(frameon=False,loc="lower right")
    prior = pd.read_csv(HERE/"prior.csv")
    for d,tag,col in [(-1,"Start",TEAL),(1,"Far end",ORANGE)]:
        s = prior[prior.direction==d].groupby("prior_span").old_tail.median()
        b.plot(s.index,s.values,label=tag,color=col,marker="o",lw=2)
    b.axhline(.5,ls=":",color="black",label="Median enters open tail")
    b.set(xlabel="Prior reference span (m)",ylabel="Median tail mass over 87 rows",
          title="B   Original posterior   |   Same observations",ylim=(0,1),xticks=[35,70,140])
    b.legend(frameon=False)
    fig.savefig(HERE/"sensitivity.png",dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    funnel()
    temporal()
