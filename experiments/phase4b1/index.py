"""Fingerprint the original replay inputs without storing private paths or raw data."""
from hashlib import sha256
import json
from pathlib import Path
from .profile_fit import histories
from experiments.phase4a.replay import csv_out


def fingerprint(files):
    digest = sha256()
    for path in files:
        digest.update(path.name.encode())
        digest.update(sha256(path.read_bytes()).digest())
    return digest.hexdigest()


if __name__ == "__main__":
    rows = []
    for run, decision in histories():
        result = decision.parents[3]/"result.json"
        scene = Path(json.loads(result.read_text())["scene_dir"])
        views = sorted(decision.parent.glob("view_*.npz"))
        rows.append(dict(run=run, views=len(views), observations=fingerprint([decision, *views]),
                         evaluation=fingerprint([result, scene/"scene.json", scene/"ground_truth.json", scene/"field.world"])))
    csv_out(Path(__file__).with_name("sources.csv"), rows)
