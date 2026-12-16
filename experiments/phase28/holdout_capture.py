"""Generate the frozen unseen fields after the development gate passes."""

import json
import math
from pathlib import Path
import sys
import yaml
from experiments.phase26.viewpoints.capture import SCENES, capture

HERE = Path(__file__).parent
PROFILE = HERE.parent / "phase26/viewpoints/transverse.yaml"


def capture_held_out(root, plugin, install, gate):
    checks = json.loads(gate.read_text())["imu"]
    if len(checks) != 4 or not all(case["passed"] for case in checks):
        raise SystemExit("Development gate did not pass")
    profile = yaml.safe_load(PROFILE.read_text())
    profile["actions"][:0] = [
        dict(type="rotate_to", yaw_deg=25.0, speed_rad_s=0.65, timeout_s=13.0),
        dict(type="observe", label="initial_oblique", duration_s=1.0),
        dict(type="rotate_to", yaw_deg=0.0, speed_rad_s=0.65, timeout_s=13.0),
    ]
    spec = root / "holdout_profile.yaml"
    spec.write_text(yaml.safe_dump(profile))
    for name in ("wide", "asymmetric"):
        path = HERE / (name + ".yaml")
        yaw = yaml.safe_load(path.read_text())["field"]["heading_deg"]
        SCENES[name] = (str(path), str(math.radians(yaw)))
        capture(
            root / name,
            name,
            "transverse",
            profile=spec,
            pose_plugin=plugin,
            sim_install=install,
        )


if __name__ == "__main__":
    capture_held_out(*map(Path, sys.argv[1:]))
