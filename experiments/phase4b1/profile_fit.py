"""Measure unchanged feature extraction separately from cached inference."""
import json
from multiprocessing import Pool
from pathlib import Path
from time import perf_counter
from experiments.phase4a.replay import sessions, csv_out, load_views, crop_indices, refit


def histories():
    for run, p in sessions():
        if run.startswith("3d_") and json.loads(p.read_text()).get("geographic_anchor"):
            yield run, p


def measure(pair):
    run, path = pair
    dec, views = load_views(path)
    rows = []
    for n in range(1, len(views)+1):
        chosen = crop_indices(views[:n], dec["history"][:n])
        t = perf_counter()
        f = refit(views[:n], chosen)
        rows.append(dict(run=run, view=n, fit_ms=1000*(perf_counter()-t),
                         rows=len(f.get("offsets_m", [])), selected=len(chosen)))
    return rows


if __name__ == "__main__":
    with Pool(4) as pool:
        csv_out(Path(__file__).with_name("fit.csv"), sum(pool.map(measure, histories()), []))
