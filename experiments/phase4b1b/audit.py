"""Reproduce the external checks without writing to either external workspace."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[2]
external = Path.home()/".gemini/antigravity/scratch/geozigzag_phase4_validation"
with tempfile.TemporaryDirectory() as temp:
    tmp = Path(temp)
    for name in ("repros/audit_astra_phase4b1.py","tests/adversarial_test_bank.py"):
        source = (external/name).read_text().splitlines()
        replacements = dict(ASTRA_ROOT=root, OUT_PATH=tmp/"audit.json", BASE_DIR=tmp)
        script = tmp/Path(name).name
        script.write_text("\n".join(f"{line.split(' = ')[0]} = {str(replacements[line.split(' = ')[0]])!r}"
                                    if line.split(" = ")[0] in replacements else line for line in source))
        subprocess.run([sys.executable, "-B", str(script)], check=True)
    rep = json.loads((tmp/"results/adversarial_prototype_report.json").read_text())
    assert len(rep["details"]) == 16
    assert rep == json.loads((external/"results/adversarial_prototype_report.json").read_text())
    print(json.dumps(json.loads((tmp/"audit.json").read_text())["confirmed_still_active_bugs"], indent=2))
