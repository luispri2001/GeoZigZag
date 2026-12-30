"""Score the actual L0 shared end separately from the individual row spans."""
import json
from pathlib import Path
import math
import pandas as pd
from experiments.phase4b1.profile_fit import histories
from experiments.phase4a.replay import csv_out

HERE = Path(__file__).parent


def score():
    data = pd.read_csv(HERE/"endpoints.csv").query("direction==1 and final==1")
    rows = []
    for run,path in histories():
        dec = json.loads(path.read_text())
        folder = Path(json.loads((path.parents[3]/"result.json").read_text())["scene_dir"])
        scene = json.loads((folder/"scene.json").read_text())
        g = data[data.run==run]
        delta = (dec["geographic_anchor"]["origin_yaw_enu_rad"]+
                 g.l0_angle.iloc[0]-math.radians(scene["heading_deg"]))
        common = g.l0.quantile(.75)
        for r in g.itertuples():
            rows.append(dict(run=run,row=r.row,shared_u=common,individual_error=r.l0_error,
                             shared_error=r.l0_error+(common-r.l0)*math.cos(delta)))
    return pd.DataFrame(rows)


if __name__ == "__main__":
    df = score()
    p = pd.read_csv(HERE.parents[1]/"PHASE4B1B_OFFLINE_RESULTS.csv").query("final==1")
    df = df.merge(p[["run","l0_shared"]],on="run",validate="many_to_one")
    csv_out(HERE/"shared.csv",df.to_dict("records"))
    x = df[df.l0_shared==1]
    for name in ("shared_error","individual_error"):
        print(name,len(x),x[name].abs().median(),x[name].min(),(x[name].abs()>.25).sum(),
              (x.groupby("run")[name].min()<-.85).sum())
