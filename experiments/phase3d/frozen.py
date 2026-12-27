"""Re-certify an archived sensor-only observation for paired simulation diagnostics."""

import json
import math
from pathlib import Path
import numpy as np
from geozigzag.longitudinal import assess


def archived_decision(source):
    recon = next(source.glob("studio_sessions/*/recon"))
    decision = json.loads((recon / "decision.json").read_text())
    views = []
    for path in sorted(recon.glob("view*.npz")):
        with np.load(path) as data:
            views.append(dict(points=data["points"], pose=data["pose"]))
    if len(views) != decision["observations"] or not decision.get("geographic_anchor"):
        raise ValueError("Incomplete observation archive")
    decision["longitudinal"] = assess(decision["final_fit"], views)
    return decision


def stage(source, session):
    import yaml

    d = archived_decision(source)
    if d["longitudinal"]["status"] != "confirmed_observed":
        raise ValueError("Unconfirmed archived endpoints")
    meta = json.loads(next(source.glob("studio_sessions/*/session.json")).read_text())
    if (
        meta["session_id"] != session.name
        or meta["robot_ns"] != "/wildboar_sim"
        or not meta["use_sim_time"]
        or meta["ros_domain_id"] != 221
    ):
        raise ValueError("Wrong simulated session")
    (session / "recon").mkdir(parents=True)
    (session / "session.json").write_text(json.dumps(meta))
    (session / "recon/decision.json").write_text(json.dumps(d))
    # Reproduce the final blind FLU displacement from the same initial spawn.
    initial = yaml.safe_load((source / "spawn_sim_only.yaml").read_text())["robot_pose"]
    x, y, a = d["history"][-1]["pose"]
    t = math.radians(initial["yaw_deg"])
    return dict(
        spawn_x_m=initial["x_m"] + x * math.cos(t) - y * math.sin(t),
        spawn_y_m=initial["y_m"] + x * math.sin(t) + y * math.cos(t),
        spawn_yaw_deg=math.degrees(a + t),
    )
