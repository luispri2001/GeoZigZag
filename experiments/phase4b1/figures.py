"""Read-only diagnostic panels. Requires the simulation archive for the row map."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from .profile_fit import histories
from .replay import read, infer, load_views
from .bridge import diagnostic_plan, posterior_fit

HERE = Path(__file__).parent
COLORS = ("#00796b", "#bb4b27", "#405ab4", "#914381")
plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                     "axes.titlelocation": "left", "font.size": 10})


def panels():
    records = pd.read_csv(HERE/"rows.csv")
    far = records[records.direction == 1]
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout="constrained")
    d06 = far[far.run.str.contains("D06") & (far.final == 1)]
    x = np.arange(4)
    a, b, c, d = axes.flat
    a.bar(x-.18, d06.det_error, width=.36, color="#526575", label="Deterministic")
    a.bar(x+.18, d06.support_error, width=.36, color=COLORS[1], label="B+ support proxy")
    a.axhline(0, color="black", lw=.6)
    a.set(xticks=x, xticklabels=x+1, xlabel="Row", ylabel="Error vs last stem (m)",
          title="A   D06   |   Gaps affect individual rows")
    a.legend(frameon=False, loc="lower right")
    for j, group in far[far.run.str.endswith("auto11")].groupby("row"):
        b.plot(group.view, group.support_m, color=COLORS[j], label=f"Row {j+1}")
        c.plot(group.view, group["tail"], color=COLORS[j])
    b.legend(frameon=False, ncol=3, loc="upper left")
    b.set(ylabel="Observed support (m)", title="B   D11   |   Exterior observations", ylim=(0, 23))
    c.set(ylabel="Posterior mass above 35 m", ylim=(0, 1),
          title="C   D11   |   Far endpoints remain open")
    for ax in (b, c):
        ax.set_xlabel("Chronological view")
        for t in (14, 28):
            ax.axvline(t, color="#59636c", ls=":", lw=1)
    mc = pd.read_csv(HERE/"convergence.csv")
    for i, (p, group) in enumerate(mc.groupby("true_p")):
        d.plot(group.draws, 100*group.rmse, "o-", color=COLORS[i], label=f"p = {p:.0%}")
    d.set(xscale="log", xlabel="Samples per replicate", ylabel="RMSE (percentage points)",
          title="D   Synthetic   |   Monte Carlo error, 24 seeds")
    d.legend(frameon=False)
    fig.savefig(HERE/"diagnostics.png", dpi=150)
    plt.close(fig)


def map_view():
    run, path = next(p for p in histories() if p[0].endswith("auto11"))
    dec, views = load_views(path)
    read(path, views, dec)
    outputs, b = infer(run, dec, views)
    out = outputs[-1][0]
    t = b.transverse
    mission, _ = diagnostic_plan(dec["geographic_anchor"], posterior_fit(b), b.fit["angle_rad"])
    fig, ax = plt.subplots(figsize=(12, 4), layout="constrained")
    ax.set_facecolor("#f1f3f5")
    u = np.linspace(0, 22, 300)
    a = t.theta_hat_rad-b.fit["angle_rad"]
    for j, y in enumerate(t.y_hat_m):
        line = y + u*np.tan(a)
        sd = np.sqrt(t.cov_theta_y[j+1, j+1]+2*u*t.cov_theta_y[0, j+1]/np.cos(a)**2
                     +u**2*t.cov_theta_y[0, 0]/np.cos(a)**4)
        ax.fill_between(u, line-1.96*sd, line+1.96*sd, color=COLORS[j], alpha=.13)
        lo, hi = b.ends[j+len(t.y_hat_m)].max_crop_u_seen_m, b.ends[j].max_crop_u_seen_m
        mask = (u >= lo) & (u <= hi)
        ax.plot(u[mask], line[mask], color=COLORS[j], lw=2)
        ax.plot(u[~(u <= hi)], line[u > hi], color=COLORS[j], ls=":")
        soil = np.array([s for v in b.records for s in v.row_summaries[j].u_ground_pts])
        ax.scatter(soil, y-.13+soil*np.tan(a), s=2, color="#846336", alpha=.35)
        ax.text(hi, y+hi*np.tan(a)+.11, f"R{j+1}  {hi:.1f} m", fontsize=9)
    ax.plot(*mission.path_xy_m.T, color="#172937", ls="--", lw=1.1)
    ax.set(xlabel="Along reference (m)    •    Solid = crop support    •    Dotted = unknown    •    Brown = soil returns    •    Dashed = dry run",
           ylabel="Normal offset (m)", xlim=(-.2, 22), ylim=(-1.7, 2.3))
    ax.set_title(f"D11 auto11   /   view 39     |     {out['reason']}     |     conditional risk {out['conditional']:.1%}\n"
                 "Shading shows uncalibrated 95% transverse bands. Labels mark support proxies, not confirmed ends.", fontsize=11)
    fig.savefig(HERE/"field.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    panels()
    map_view()
