"""Generate numerical tables without publishing absolute field coordinates."""
import json
from pathlib import Path
import sys

PRIMARY = ("Straight", "Roundtrip 1", "Roundtrip 2")
CONTROLS = ("Static", "Full 1", "Full 2")


def fmt(v, places=2):
    return "—" if v is None else f"{v:.{places}f}"


def main(root):
    data = json.loads((root / "comparisons.json").read_text())
    variants = list(dict.fromkeys(r["variant"] for r in data))
    variants.sort(key=lambda name: (name != "original", name))
    lookup = {(r["variant"], r["bag"]): r for r in data}
    print("## All recordings")
    print()
    print("The last column reports failures of the frozen comparative criteria. A control can change abstention reason and still remain a negative.")
    print()
    columns = ["Bag", "Variant", "Automatic outcome", "Source", "Pairs", "SQLite MB",
               "Wall s", "CPU s", "Peak MiB", "Walls/lanes", "Orientation °", "Spacing m",
               "Contiguous m", "Waypoints", "Clearance m", "Comparative failures"]
    print("| " + " | ".join(columns) + " |")
    print("|" + "|".join("---" for _ in columns) + "|")
    for v in variants:
        for name in (*PRIMARY, *CONTROLS):
            r = lookup.get((v, name))
            if r is None:
                continue
            cpu = (r["cpu_user_s"] + r["cpu_system_s"]) if r["cpu_user_s"] is not None else None
            cols = [name, v, r["status"].removeprefix("ABSTAINED_"), r["source"] or "—",
                    str(r.get("retained_pairs", "—")), fmt(r.get("db_bytes", 0) / 1e6, 1),
                    fmt(r["seconds"]), fmt(cpu), fmt(r.get("rss_kib", 0) / 1024, 1),
                    f'{r["wall_count"]}/{r["lane_count"]}' if r["wall_count"] is not None else "—",
                    fmt(r["row_direction_deg"]), fmt(r["row_spacing_m"], 3),
                    fmt(r["longest_contiguous_observed_span_m"]), str(r["waypoints"] or "—"),
                    fmt(r["clearance_m"], 3), ", ".join(r["screening_failures"]) or "—"]
            print("| " + " | ".join(cols) + " |")
    print()
    print("## Codec microbenchmarks")
    print()
    print("Mean workstation codec-plus-conversion time per image over the three primary bags. Decode is measured separately during bag materialization. SQLite reduction includes all telemetry.")
    print()
    print("| Variant | Codec | Images | Encode ms/image | Decode ms/image | Primary SQLite reduction |")
    print("|---|---|---:|---:|---:|---:|")
    full = sum(lookup["original", name]["db_bytes"] for name in PRIMARY)
    for v in variants:
        group = [lookup[v, name] for name in PRIMARY if (v, name) in lookup]
        if len(group) < 3:
            continue
        saving = 100 * (1 - sum(r.get("db_bytes", 0) for r in group) / full)
        for codec in ("jpeg90", "jpeg80", "jpeg70", "png", "depth-only"):
            n = sum(r.get(codec + "_frames", 0) for r in group)
            if n:
                enc = sum(r.get(codec + "_encode_s", 0) for r in group) * 1000 / n
                dec = sum(r.get(codec + "_decode_s", 0) for r in group) * 1000 / n
                print(f"| {v} | {codec} | {n} | {enc:.3f} | {dec:.3f} | {saving:.2f}% |")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
