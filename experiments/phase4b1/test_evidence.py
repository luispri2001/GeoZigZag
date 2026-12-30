"""Regression checks on the archived, labeled diagnostic tables only."""
import csv
import math
from pathlib import Path
import pytest

HERE = Path(__file__).parent


def read(name):
    with (HERE/name).open() as f:
        return list(csv.DictReader(f))


def test_matched_histories_and_evidence_keys():
    prefixes = read("../../PHASE4B1_EXPERIMENTAL_RESULTS.csv")
    fits = read("fit.csv")
    sources = read("sources.csv")
    assert len(prefixes) == len(fits) == sum(int(s["views"]) for s in sources) == 481
    assert len(sources) == 24
    assert [(r["run"], r["view"]) for r in prefixes] == [(r["run"], r["view"]) for r in fits]
    assert all(r["action"] == "ABSTAIN" and r["complete"] == "0" for r in prefixes)
    assert len(read("omissions.csv")) == 750
    final = [r for r in prefixes if int(r["final"])]
    assert sum(int(r["det_confirmed"]) for r in final) == 17
    assert sum(int(r["crop_intersections"]) > 0 for r in final) == 17
    assert sum(int(r["det_crop_intersections"]) > 0 for r in final) == 5


def test_d06_and_d11_regression():
    rows = read("rows.csv")
    far = [r for r in rows if r["direction"] == "1" and r["final"] == "1"]
    assert len(far) == 87
    assert all(math.isinf(float(r["median"])) and not r["error"] for r in far)
    d06 = [r for r in far if "D06" in r["run"]]
    assert [float(r["det_error"]) for r in d06[:2]] == pytest.approx([-4.895, -3.114], abs=.001)
    d11 = [r for r in read("../../PHASE4B1_EXPERIMENTAL_RESULTS.csv") if r["run"].endswith("auto11")]
    assert next(int(r["view"]) for r in d11 if int(r["ready"])) == 14
    assert next(int(r["view"]) for r in d11 if int(r["det_confirmed"])) == 28
    assert not any(int(r["far_confirmed"]) for r in d11)
