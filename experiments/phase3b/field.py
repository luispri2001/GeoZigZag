"""Build simulation inputs and separate offline truth. Never import from the robot."""

import argparse
from dataclasses import asdict, dataclass
import json
from math import cos, sin, radians
from pathlib import Path
from random import Random
from .maize import Mesh, STAGES, grow


@dataclass(frozen=True)
class Field:
    seed: int = 17
    rows: int = 4
    length_m: float = 8
    pitch_m: float = 0.75
    pitches_m: tuple = ()
    in_row_m: float = 10000 / (90000 * 0.75)
    heading_deg: float = 0
    stage: str = "V6"
    headland_m: tuple = (3, 3)
    skew_m: tuple = (0, 0)
    side_m: float = 2
    missing_fraction: float = 0.06
    gaps: tuple = ()
    jitter_m: float = 0.018
    drift_m: float = 0.018
    height_m: float | None = None
    leaves: int | None = None
    leaf_length_m: float | None = None
    leaf_width_m: float | None = None
    azimuth_deg: float | None = None
    scatter_deg: float = 14
    variation: float = 0.14

    def __post_init__(self):
        json.dumps(asdict(self), allow_nan=False)
        if (
            type(self.rows) != int
            or self.rows < 2
            or self.stage not in STAGES
            or len(self.pitches_m) not in (0, self.rows - 1)
            or len(self.skew_m) != 2
            or len(self.headland_m) != 2
            or min(
                self.pitch_m,
                *self.headland_m,
                self.side_m,
                self.in_row_m,
                *self.pitches_m,
            )
            <= 0
            or self.length_m < self.in_row_m
            or any(abs(k) >= d for k, d in zip(self.skew_m, self.headland_m))
            or not 0 <= self.missing_fraction < 1
            or not 0 <= self.variation < 1
            or min(self.jitter_m, self.drift_m, self.scatter_deg) < 0
            or self.jitter_m >= self.in_row_m * 0.5
            or any(
                v is not None and v <= 0
                for v in (self.height_m, self.leaf_length_m, self.leaf_width_m)
            )
            or self.leaves is not None
            and (type(self.leaves) != int or self.leaves < 2)
            or any(not 1 <= r <= self.rows or lo >= hi for r, lo, hi in self.gaps)
        ):
            raise ValueError("Invalid plant, layout, gap or headland parameters")


def world(path, plants, yaw):
    models = []
    for p in plants:
        models.append(f"""<model name="{p["id"]}"><static>true</static>
<pose>{p["east_m"]} {p["north_m"]} {p["stem_height_m"] / 2} 0 0 0</pose>
<link name="link"><collision name="stem"><geometry><cylinder><radius>{p["radius_m"]}</radius>
<length>{p["stem_height_m"]}</length></cylinder></geometry></collision></link></model>""")
    box = "<geometry><box><size>400 400 0.2</size></box></geometry>"
    return f"""<sdf version="1.6"><world name="default">
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><latitude_deg>42.6</latitude_deg>
<longitude_deg>-5.57</longitude_deg><elevation>840</elevation><heading_deg>180</heading_deg></spherical_coordinates>
<scene><ambient>0.62 0.63 0.61 1</ambient><background>0.61 0.78 0.92 1</background><shadows>true</shadows></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><direction>0.5 0.4 -0.85</direction>
<diffuse>0.95 0.9 0.8 1</diffuse><specular>0.1 0.1 0.1 1</specular></light>
<model name="soil"><static>true</static><pose>0 0 -0.1 0 0 0</pose><link name="soil">
<collision name="ground">{box}</collision><visual name="soil">{box}<material>
<script><uri>{(path / "materials").as_uri()}</uri><uri>file://media/materials/textures</uri>
<name>Phase3B/Soil</name></script></material></visual></link></model>
<model name="maize"><static>true</static><pose>0 0 0 0 0 {yaw}</pose><link name="crop">
<visual name="canopy"><geometry><mesh><uri>{(path / "canopy.obj").as_uri()}</uri></mesh></geometry></visual>
</link></model>{"".join(models)}</world></sdf>
"""


def generate(spec, path):
    path = Path(path).resolve()
    path.mkdir(parents=True, exist_ok=False)
    pitches = spec.pitches_m or [spec.pitch_m] * (spec.rows - 1)
    offsets = [sum(pitches[:i]) - sum(pitches) / 2 for i in range(spec.rows)]
    half = spec.length_m / 2
    side = offsets[-1] + spec.side_m
    boundary = [
        [sign * (half + spec.headland_m[k]) + s * spec.skew_m[k], s * side]
        for k, sign, s in [(0, -1, -1), (1, 1, -1), (1, 1, 1), (0, -1, 1)]
    ]
    mesh = Mesh()
    plants, missing = [], []
    yaw = radians(spec.heading_deg)
    n = int(spec.length_m / spec.in_row_m + 1e-8)
    for row, offset in enumerate(offsets, 1):
        for slot in range(n):
            key = f"{spec.seed}:{row}:{slot}"
            rng = Random(key)
            x = (slot - (n - 1) / 2) * spec.in_row_m + rng.uniform(
                -1, 1
            ) * spec.jitter_m
            y = (
                offset
                + spec.drift_m * sin(x * 0.85 + row)
                + rng.uniform(-1, 1) * spec.jitter_m
            )
            entry = dict(
                row=row,
                slot=slot,
                x_m=x,
                y_m=y,
                east_m=x * cos(yaw) - y * sin(yaw),
                north_m=x * sin(yaw) + y * cos(yaw),
                id=f"plant_r{row:03}_p{slot:04}",
            )
            if rng.random() < spec.missing_fraction or any(
                r == row and a <= x <= b for r, a, b in spec.gaps
            ):
                missing.append(entry)
                continue
            plants.append(dict(**entry, **grow(mesh, spec, "plant:" + key, x, y)))
    if not plants:
        raise ValueError("No emerged plants")
    mesh.save(path)
    (path / "materials").mkdir()
    (path / "materials/soil.material").write_text("""material Phase3B/Soil
{
  technique
  {
    pass
    {
      ambient 0.55 0.42 0.34 1
      diffuse 0.65 0.49 0.39 1
      texture_unit
      {
        texture dirt_diffusespecular.png
        scale 0.006 0.006
        filtering anisotropic
        max_anisotropy 8
      }
    }
  }
}
""")
    (path / "field.world").write_text(world(path, plants, yaw))
    data = dict(
        **asdict(spec),
        offsets_m=offsets,
        boundary=boundary,
        emerged=len(plants),
        missing=len(missing),
        seeds_ha=10000 / (sum(pitches) / len(pitches) * spec.in_row_m),
        surface_triangles=sum(map(len, mesh.faces.values())),
        triangles=sum(
            len(v) * (2 if k.startswith("leaf") or k in ("dry", "vein") else 1)
            for k, v in mesh.faces.items()
        ),
    )
    data["height_m"] = spec.height_m or STAGES[spec.stage][0]
    for name, obj in [
        ("scene", data),
        ("ground_truth", dict(plants=plants, missing=missing)),
    ]:
        (path / (name + ".json")).write_text(
            json.dumps(obj, indent=2, allow_nan=False) + "\n"
        )
    return json.loads((path / "scene.json").read_text())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(
        json.dumps(generate(Field(**json.loads(args.config.read_text())), args.output))
    )
