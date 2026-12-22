"""Seeded, distichous maize geometry in metres. Stage dimensions are hypotheses."""

from collections import defaultdict
from math import cos, sin, pi, radians
from random import Random

# nominal height, stem fraction, visible leaves, blade length/width, stem radius
STAGES = {
    "V3": (0.26, 0.37, 5, 0.22, 0.031, 0.005),
    "V6": (0.68, 0.51, 8, 0.49, 0.055, 0.009),
    "V10": (1.43, 0.68, 12, 0.78, 0.079, 0.013),
    "VT": (2.65, 0.88, 16, 0.91, 0.086, 0.015),
}
COLORS = dict(
    leaf0="25451b",
    leaf1="345e1d",
    leaf2="467625",
    leaf3="598b28",
    leaf4="709f35",
    leaf5="89ad3e",
    stem="789632",
    vein="99b94b",
    tassel="c4ae65",
    dry="ad884b",
    husk="89a64a",
    silk="995027",
)


class Mesh:
    def __init__(self):
        self.vertices = []
        self.faces = defaultdict(list)

    def strip(self, rings, materials):
        start = len(self.vertices) + 1
        n = len(rings[0])
        for ring in rings:
            self.vertices.extend(ring)
        for i in range(len(rings) - 1):
            for j, mat in enumerate(materials):
                a = start + i * n + j
                b = start + i * n + (j + 1) % n
                self.faces[mat].extend(((a, b, b + n), (a, b + n, a + n)))

    def rod(self, x, y, z, h, r, mat, dx=0, dy=0, taper=0.68, n=7):
        self.strip(
            [
                [
                    (
                        x + t * dx + k * r * cos(i * 2 * pi / n),
                        y + t * dy + k * r * sin(i * 2 * pi / n),
                        z + t * h,
                    )
                    for i in range(n)
                ]
                for t, k in [(0, 1), (1, taper)]
            ],
            [mat] * n,
        )

    def save(self, path):
        with (path / "canopy.mtl").open("w") as f:
            for name, hexa in COLORS.items():
                rgb = " ".join(f"{v / 255:.4f}" for v in bytes.fromhex(hexa))
                f.write(f"newmtl {name}\nKa {rgb}\nKd {rgb}\nKs 0.04 0.04 0.02\n")
        with (path / "canopy.obj").open("w") as f:
            f.write("mtllib canopy.mtl\n")
            f.writelines("v %.6f %.6f %.6f\n" % v for v in self.vertices)
            for name, triangles in self.faces.items():
                f.write(f"g {name}\nusemtl {name}\n")
                f.writelines("f %d %d %d\n" % face for face in triangles)

            # Ogre culls back faces. Cycles reads only the first copy.
            f.write("# reverse faces\n")
            for name, triangles in self.faces.items():
                if name.startswith("leaf") or name in ("vein", "dry"):
                    f.write(f"g back_{name}\nusemtl {name}\n")
                    f.writelines("f %d %d %d\n" % face[::-1] for face in triangles)


def grow(mesh, spec, key, x, y):
    rng = Random(key)
    h, fraction, count, length, width, radius = STAGES[spec.stage]

    def variation():
        return rng.uniform(1 - spec.variation, 1 + spec.variation)

    h = (spec.height_m or h) * variation()
    stem = h * fraction
    radius *= variation()
    start = len(mesh.vertices)
    mesh.rod(x, y, 0, stem, radius, "stem", taper=0.42, n=9)
    first_leaf = len(mesh.vertices)
    axis = (
        rng.uniform(0, 2 * pi)
        if spec.azimuth_deg is None
        else radians(spec.azimuth_deg)
    )
    hue = rng.choice([1, 2, 2, 3])
    count = spec.leaves or count
    for i in range(count):
        rank = i / (count - 1)
        size = 0.5 + 0.5 * sin(pi * rank) ** 0.7
        az = axis + i * pi + radians(rng.gauss(0, spec.scatter_deg))
        yaw = rng.uniform(-0.45, 0.45)
        twist = rng.uniform(-1.3, 1.3)
        blade = (spec.leaf_length_m or length) * size * variation()
        span = (spec.leaf_width_m or width) * size * variation()
        base = radians(53 - 40 * rank + rng.uniform(-8, 8))
        bend = radians(102 - 64 * rank + rng.uniform(-18, 18))
        px, py, pz = x, y, stem * (0.09 + 0.88 * rank)
        rings = []
        for j in range(13):
            t = j / 12
            a = az + yaw * t * t
            angle = base + bend * t**1.25
            if j:
                px += blade / 12 * sin(angle) * cos(a)
                py += blade / 12 * sin(angle) * sin(a)
                pz = max(0.014, pz + blade / 12 * cos(angle))
            half = (
                span
                * 0.5
                * (0.43 + 0.75 * sin(pi * t**0.8) ** 0.72)
                * (1 - 0.97 * t**4)
            )
            bank = twist * t**1.5
            ring = []
            for u in (-1, -0.045, 0.045, 1):
                side = half * u * cos(bank)
                lift = half * (
                    u * sin(bank) + abs(u) * (0.24 + 0.13 * sin(21 * t + az + u))
                )
                ring.append(
                    (px - side * sin(a), py + side * cos(a), max(0.002, pz + lift))
                )
            rings.append(ring)
        color = "leaf" + str(
            min(5, max(0, hue + rng.choice([-1, 0, 0, 1]) + int(rank > 0.8)))
        )
        if spec.stage == "VT" and i < 2 and rng.random() < 0.65:
            color = "dry"
        mesh.strip(rings, [color, "vein" if color != "dry" else color, color])
    if spec.stage == "VT":
        mesh.rod(x, y, stem, h - stem, 0.004, "tassel", taper=0.14)
        for j in range(13):
            a = j * 2.4
            mesh.rod(
                x,
                y,
                stem + j * 0.006,
                rng.uniform(0.09, 0.22),
                0.0025,
                "tassel",
                0.095 * cos(a),
                0.095 * sin(a),
                0.22,
                4,
            )
        dx, dy = 0.065 * cos(axis), 0.065 * sin(axis)
        mesh.rod(x, y, stem * 0.49, 0.21, 0.027, "husk", dx, dy)
        mesh.rod(
            x + dx,
            y + dy,
            stem * 0.49 + 0.21,
            0.047,
            0.012,
            "silk",
            dx * 0.4,
            dy * 0.4,
            0.2,
        )
    return dict(
        height_m=max(v[2] for v in mesh.vertices[start:]),
        lowest_leaf_m=min(v[2] for v in mesh.vertices[first_leaf:]),
        stem_height_m=stem,
        radius_m=radius,
        vertex_range=[start, len(mesh.vertices)],
    )
