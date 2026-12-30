"""Reproduce Neon synthetic CE1–CE5 without writing to the source directory.

Usage: python3 experiments/phase4b1/reproduce_neon.py [--source PATH]
Requires the original methodology directory, NumPy and Matplotlib.
"""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


DEFAULT_SOURCE = Path("/home/robotica/.gemini/antigravity/scratch/geozigzag_phase4_methodology")


def reproduce(source):
    source = Path(source).resolve()
    expected = json.loads((source / "results/prototype_results.json").read_text())
    with tempfile.TemporaryDirectory(prefix="geozigzag-neon-") as tmp:
        root = Path(tmp)
        prototypes = root / "prototypes"
        prototypes.mkdir()
        for path in (source / "prototypes").glob("*.py"):
            shutil.copyfile(path, prototypes / path.name)
        runner = prototypes / "run_counterexamples_and_benchmarks.py"
        script = runner.read_text()
        # Change only the output directory assignment in the copied runner.
        original = 'OUT_DIR = "/home/robotica/.gemini/antigravity/scratch/geozigzag_phase4_methodology"'
        if script.count(original) != 1:
            raise ValueError("Unexpected Neon runner output-directory assignment")
        runner.write_text(script.replace(original, "OUT_DIR = " + repr(str(root)), 1))
        subprocess.run([sys.executable, str(runner)], cwd=prototypes,
                       check=True, stdout=subprocess.DEVNULL)
        actual = json.loads((root / "results/prototype_results.json").read_text())
        for key in ("ce1", "ce2", "ce3", "ce4", "ce5"):
            if actual[key] != expected[key]:
                raise AssertionError(f"{key} differs from archived Neon results")
    return "CE1–CE5 exactly match archived JSON; host timings excluded."


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    print(reproduce(parser.parse_args().source))


if __name__ == "__main__":
    main()
