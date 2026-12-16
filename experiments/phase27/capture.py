"""Run isolated Gazebo captures requiring an independent pose sidecar."""

import sys
from pathlib import Path
import yaml
from experiments.phase26.viewpoints.capture import BASE, HERE, capture


def main():
    root = Path(sys.argv[1]).resolve()
    for mode in sys.argv[2:]:
        spec = (
            BASE / "straight.yaml"
            if mode == "longitudinal"
            else HERE / (mode + ".yaml")
        )
        profile = yaml.safe_load(spec.read_text())
        profile["actions"][:0] = [
            dict(type="rotate_to", yaw_deg=25.0, speed_rad_s=0.65, timeout_s=13.0),
            dict(type="observe", label="initial_oblique", duration_s=1.0),
            dict(type="rotate_to", yaw_deg=0.0, speed_rad_s=0.65, timeout_s=13.0),
        ]
        path = root / (mode + ".yaml")
        path.write_text(yaml.safe_dump(profile))
        scene = "holdout" if mode in ("elbow", "complement") else "nominal"
        capture(
            root / mode,
            scene,
            mode,
            profile=path,
            pose_plugin=root / "libgzz_pose.so",
            sim_install=root / "install",
        )


if __name__ == "__main__":
    main()
