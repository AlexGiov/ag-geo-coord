"""Generate test/unit/geo_reference_vectors.h, the reference cases of the unit tests.

The references are independent of the library:
  - distances and bearings: Karney's geodesic on WGS84 (GeographicLib);
  - distances at a height above the ellipsoid: chord between ECEF positions, plus the
    chord-to-arc correction;
  - line crossings: intersection of straight lines in a gnomonic projection, in which
    geodesics are straight.

All coordinates are multiples of 1e-7 degrees, so the same cases are exact at both
resolutions of the library. The output is deterministic (fixed seed).

Requirements: Python 3.10 or later, `pip install geographiclib`.
Usage: `python gen_reference_vectors.py` (rewrites the header next to the unit tests).
"""

import math
import random
from pathlib import Path

from geographiclib.geodesic import Geodesic

G = Geodesic.WGS84
A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)
OUT = Path(__file__).resolve().parent.parent / "unit" / "geo_reference_vectors.h"
GNOMONIC = Geodesic.AZIMUTH | Geodesic.REDUCEDLENGTH | Geodesic.GEODESICSCALE

ORIGINS = [(0.0, 9.28), (15.5, -74.0), (-33.9, 151.2), (45.62, 9.28), (60.17, 24.94), (75.0, -40.0), (84.9, 100.0),
           (45.0, 179.99), (-54.8, -68.3)]  # fmt: skip


def snap(lat, lon):
    """Round to 1e-7 degrees; return integers in units of 1e-9 degrees."""
    lon = (lon + 180.0) % 360.0 - 180.0
    return round(lat * 1e7) * 100, round(lon * 1e7) * 100


def deg(point):
    return point[0] * 1e-9, point[1] * 1e-9


def offset_point(origin, east, north):
    r = G.Direct(origin[0], origin[1], math.degrees(math.atan2(east, north)), math.hypot(east, north))
    return snap(r["lat2"], r["lon2"])


def distance_cases(rng):
    """(class, origin, a, b, distance in micrometres, bearing at the midpoint in 1e-9 degrees)."""
    cases = []
    for origin in ORIGINS:
        o = snap(*origin)
        pairs = []
        for cls, box, count in ((0, 200.0, 12), (0, 5000.0, 12), (2, 40000.0, 6)):
            # Stay within the longitude range of a local frame (0.4 degrees) at high latitudes
            east = min(box / 2, 0.35 * 111000.0 * math.cos(math.radians(origin[0])))
            for _ in range(count):
                a = offset_point(origin, rng.uniform(-east, east), rng.uniform(-box / 2, box / 2))
                b = offset_point(origin, rng.uniform(-east, east), rng.uniform(-box / 2, box / 2))
                pairs.append((cls, a, b))
        for _ in range(12):  # 5 m steps anywhere in a 5 km box
            a = offset_point(origin, rng.uniform(-2500, 2500), rng.uniform(-2500, 2500))
            r = G.Direct(*deg(a), rng.uniform(0, 360), 5.0)
            pairs.append((1, a, snap(r["lat2"], r["lon2"])))
        for cls, a, b in pairs:
            inv = G.Inverse(*deg(a), *deg(b))
            turn = (inv["azi2"] - inv["azi1"] + 180.0) % 360.0 - 180.0
            bearing = (inv["azi1"] + turn / 2) % 360.0
            cases.append((cls, o, a, b, round(inv["s12"] * 1e6), round(bearing * 1e9) % 360000000000))
    return cases


def ecef(lat, lon, h):
    phi, lam = math.radians(lat), math.radians(lon)
    n = A / math.sqrt(1 - E2 * math.sin(phi) ** 2)
    return ((n + h) * math.cos(phi) * math.cos(lam), (n + h) * math.cos(phi) * math.sin(lam),
            (n * (1 - E2) + h) * math.sin(phi))  # fmt: skip


def height_cases(rng):
    """(origin, height in mm, a, b, horizontal distance at that height in micrometres)."""
    cases = []
    for origin, h in (((45.62, 9.28), 500.0), ((19.40, -99.09), 2240.0), ((-16.5, -68.15), 3640.0), ((60.17, 24.94), 0.0)):
        o = snap(*origin)
        for _ in range(8):
            a = offset_point(origin, rng.uniform(-1500, 1500), rng.uniform(-1500, 1500))
            r = G.Direct(*deg(a), rng.uniform(0, 360), rng.uniform(20.0, 1000.0))
            b = snap(r["lat2"], r["lon2"])
            inv = G.Inverse(*deg(a), *deg(b))
            phi, alpha = math.radians(deg(a)[0]), math.radians(inv["azi1"])
            w2 = 1 - E2 * math.sin(phi) ** 2
            m, n = A * (1 - E2) / w2**1.5, A / math.sqrt(w2)
            radius = 1 / (math.cos(alpha) ** 2 / m + math.sin(alpha) ** 2 / n) + h
            chord = math.dist(ecef(*deg(a), h), ecef(*deg(b), h))
            cases.append((o, round(h * 1000), a, b, round((chord + chord**3 / (24 * radius**2)) * 1e6)))
    return cases


def gnomonic(centre, point):
    inv = G.Inverse(centre[0], centre[1], *deg(point), GNOMONIC)
    rho = inv["m12"] / inv["M12"]
    return rho * math.sin(math.radians(inv["azi1"])), rho * math.cos(math.radians(inv["azi1"]))


def crossing_cases(rng):
    """(a, b, from, to, direction, fraction in units of 2^-32).

    Direction: 0 none, 1 left to right, 2 right to left, for an observer going from a to b.
    """
    cases = []
    places = [(45.62, 9.28), (-33.9, 151.2), (60.17, 24.94), (0.0005, -78.5), (45.0, 179.99995), (79.0, 15.0)]
    while len(cases) < 120:
        centre = rng.choice(places)
        heading = rng.uniform(0, 360)
        half = rng.uniform(4, 15)
        ea, eb = G.Direct(*centre, heading, half), G.Direct(*centre, heading + 180, half)
        a, b = snap(ea["lat2"], ea["lon2"]), snap(eb["lat2"], eb["lon2"])
        kind = rng.choice(("cross", "cross", "beside", "short"))
        # Where the path meets the line through the gate: inside it, or beyond one end
        along = rng.uniform(-half + 0.5, half - 0.5) if kind != "beside" else rng.choice((-1, 1)) * (half + rng.uniform(0.5, 20))
        meet = G.Direct(*centre, heading if along >= 0 else heading + 180, abs(along))
        course = heading + rng.choice((90, -90)) + rng.uniform(-60, 60)
        step, part = rng.uniform(0.5, 12.0), rng.uniform(0.05, 0.95)
        start = -part * step if kind != "short" else -step * rng.uniform(1.2, 3.0)
        track = G.Line(meet["lat2"], meet["lon2"], course)
        p1, p2 = track.Position(start), track.Position(start + step)
        q1, q2 = snap(p1["lat2"], p1["lon2"]), snap(p2["lat2"], p2["lon2"])

        # Reference from the rounded points, on a plane where geodesics are straight
        (ax, ay), (bx, by), (x1, y1), (x2, y2) = (gnomonic(centre, p) for p in (a, b, q1, q2))
        gx, gy, px, py = bx - ax, by - ay, x2 - x1, y2 - y1
        side1 = gx * (y1 - ay) - gy * (x1 - ax)
        side2 = gx * (y2 - ay) - gy * (x2 - ax)
        if min(abs(side1), abs(side2)) < 0.02 * math.hypot(gx, gy):
            continue  # a fix within 2 cm of the line: the rounding of the points could decide
        if (side1 > 0) == (side2 > 0):
            direction, fraction = 0, 0.0
        else:
            fraction = side1 / (side1 - side2)
            hit = ((x1 + fraction * px - ax) * gx + (y1 + fraction * py - ay) * gy) / (gx * gx + gy * gy)
            if abs(hit) * math.hypot(gx, gy) < 0.05 or abs(1 - hit) * math.hypot(gx, gy) < 0.05:
                continue  # within 5 cm of an end of the gate
            if 0 < hit < 1:
                direction = 1 if side1 > 0 else 2
            else:
                direction, fraction = 0, 0.0
        cases.append((a, b, q1, q2, direction, round(fraction * 2**32)))
    return cases


def c_point(p):
    return f"{{INT64_C({p[0]}), INT64_C({p[1]})}}"


def main():
    rng = random.Random(20261228)
    dist, height, cross = distance_cases(rng), height_cases(rng), crossing_cases(rng)
    lines = [
        "/**",
        " * @file geo_reference_vectors.h",
        " * @brief Reference cases for the ag_geo_coord unit tests",
        " *",
        " * Generated by test/tools/gen_reference_vectors.py: do not edit by hand.",
        " * Coordinates are in units of 1e-9 degrees and are multiples of 100.",
        " */",
        "",
        "#ifndef GEO_REFERENCE_VECTORS_H",
        "#define GEO_REFERENCE_VECTORS_H",
        "",
        "#include <stdint.h>",
        "",
        "typedef struct {",
        "\tint64_t lat;",
        "\tint64_t lon;",
        "} ref_point_t;",
        "",
        "/** Geodesic between two points on the ellipsoid */",
        "typedef struct {",
        "\tint cls;\t\t\t  /**< 0: both points within 2.5 km of the origin; 1: 5 m apart; 2: within 20 km */",
        "\tref_point_t origin;",
        "\tref_point_t a;",
        "\tref_point_t b;",
        "\tint64_t distance_um; /**< Geodesic distance in micrometres */",
        "\tint64_t bearing_e9;\t /**< Azimuth at the midpoint in 1e-9 degrees, 0 to 360e9 */",
        "} ref_distance_t;",
        "",
        "/** Horizontal distance between two points at the same height above the ellipsoid */",
        "typedef struct {",
        "\tref_point_t origin;",
        "\tint32_t height_mm;",
        "\tref_point_t a;",
        "\tref_point_t b;",
        "\tint64_t distance_um;",
        "} ref_height_t;",
        "",
        "/** Path between two fixes and a line */",
        "typedef struct {",
        "\tref_point_t a;",
        "\tref_point_t b;",
        "\tref_point_t from;",
        "\tref_point_t to;",
        "\tint direction;\t   /**< 0: no crossing; 1: left to right; 2: right to left */",
        "\tuint32_t fraction; /**< Position of the crossing between the fixes, in units of 2^-32 */",
        "} ref_crossing_t;",
        "",
        "/* clang-format off */",
        "",
        f"static const ref_distance_t ref_distances[{len(dist)}] = {{",
    ]
    for cls, o, a, b, d, brg in dist:
        lines.append(f"\t{{{cls}, {c_point(o)}, {c_point(a)}, {c_point(b)}, INT64_C({d}), INT64_C({brg})}},")
    lines += ["};", "", f"static const ref_height_t ref_heights[{len(height)}] = {{"]
    for o, h, a, b, d in height:
        lines.append(f"\t{{{c_point(o)}, {h}, {c_point(a)}, {c_point(b)}, INT64_C({d})}},")
    lines += ["};", "", f"static const ref_crossing_t ref_crossings[{len(cross)}] = {{"]
    for a, b, p1, p2, direction, fraction in cross:
        lines.append(f"\t{{{c_point(a)}, {c_point(b)}, {c_point(p1)}, {c_point(p2)}, {direction}, UINT32_C({fraction})}},")
    lines += ["};", "", "/* clang-format on */", "", "#endif /* GEO_REFERENCE_VECTORS_H */", ""]
    OUT.write_text("\n".join(lines), encoding="ascii", newline="\r\n")
    counts = {k: sum(1 for c in cross if c[4] == k) for k in (0, 1, 2)}
    print(f"{OUT.name}: {len(dist)} distances, {len(height)} heights, {len(cross)} crossings {counts}")


if __name__ == "__main__":
    main()
