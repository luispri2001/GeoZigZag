"""Run two predetermined complementary surveys in isolated Gazebo."""

from pathlib import Path
import math
import sys
import yaml

from experiments.phase26.viewpoints.capture import SCENES, capture

HERE = Path(__file__).parent
TRANSVERSE = HERE.parent / "phase26/viewpoints/transverse.yaml"
WIDE = HERE.parent / "phase28/wide.yaml"


def observation(label, duration=1.0):
    return dict(type="observe", label=label, duration_s=duration)


def turn(yaw):
    return dict(type="rotate_to", yaw_deg=yaw, speed_rad_s=0.65, timeout_s=13.0)


def capture_cases(root, plugin, install, selected):
    SCENES["phase29_wide"] = (str(WIDE), str(math.radians(17)))
    for case, distance in (("exterior", 3.2), ("central", 1.65)):
        if selected and case not in selected:
            continue
        profile = yaml.safe_load(TRANSVERSE.read_text())
        profile["name"] = case
        profile["actions"][:0] = [turn(25.0), observation("initial_oblique"), turn(0.0)]
        drive = next(a for a in profile["actions"] if a["type"] == "drive_distance")
        drive["distance_m"] = distance
        profile["actions"][-1] = observation("transverse_complete")
        profile["actions"] += [
            turn(0.0),
            observation("along_station", 1.5),
            dict(type="drive_distance", distance_m=2.0, speed_mps=0.3, timeout_s=18.0),
            observation("along_complete"),
        ]
        spec = root / (case + ".yaml")
        with spec.open("x") as stream:
            yaml.safe_dump(profile, stream)
        capture(
            root / case,
            "phase29_wide",
            "transverse",
            profile=spec,
            pose_plugin=plugin,
            sim_install=install,
        )


if __name__ == "__main__":
    capture_cases(*map(Path, sys.argv[1:4]), sys.argv[4:])
