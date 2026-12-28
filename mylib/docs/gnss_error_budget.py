"""Numerical error budget behind gnss-coordinate-handling.md.

Reproduces the tables of that research note. Each part prints Markdown tables:

    1   resolution of the candidate representations
    2   error of the distance formulas
    2b  error of planar local frames
    3   complete calculation chains (float32, double, fixed-point)
    4   crossing-time error at a timing gate
    5   accuracy of a fixed-point CORDIC

Requirements: Python 3.9 or later, `pip install geographiclib numpy`.
Usage: `python gnss_error_budget.py [part ...]` (all parts when none is given).

Reference: Karney's geodesic on WGS84 (GeographicLib, accuracy ~15 nm).
Fixed-point variants use Python integers with explicit range checks that
emulate int32 storage and int64 intermediates. Random generators use fixed
seeds, so the output is repeatable.
"""

import math
import random
import sys

import numpy as np
from geographiclib.geodesic import Geodesic

G = Geodesic.WGS84
A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)
f32 = np.float32
INT32 = 1 << 31
INT64 = 1 << 63


def radii(phi):
    s = math.sin(phi)
    w2 = 1 - E2 * s * s
    w = math.sqrt(w2)
    return A * (1 - E2) / (w2 * w), A / w  # M (meridian), N (prime vertical)


def karney(p, q):
    return G.Inverse(p[0], p[1], q[0], q[1])["s12"]


# ----------------------------------------------------------------------------
# Part 1 - quantisation of the candidate representations
# ----------------------------------------------------------------------------
def part1():
    print("\n## Part 1 - resolution of candidate representations\n")
    m_per_deg = 2 * math.pi * A / 360  # equator, longitude direction (worst case)
    rows = [
        ("float32 degrees, |x| in [32, 64)", 2.0**-18),
        ("float32 degrees, |x| in [64, 128)", 2.0**-17),
        ("float32 degrees, |x| in [128, 180]", 2.0**-16),
        ("double degrees, |x| in [128, 180]", 2.0**-45),
        ("int32, 1e-7 deg (decimal fixed-point)", 1e-7),
        ("int32 + int8, 1e-9 deg (u-blox HP)", 1e-9),
        ("int64, 1e-9 deg (decimal fixed-point)", 1e-9),
        ("int32, Q8.23 deg (binary fixed-point)", 2.0**-23),
        ("uint32 binary angle, 2^32 per turn", 360 / 2.0**32),
        ("int64, Q8.55 deg (binary fixed-point)", 2.0**-55),
        ("uint64 binary angle, 2^64 per turn", 360 / 2.0**64),
    ]
    print("| Representation | Step (deg) | Step on the ground (mm) |")
    print("| --- | --- | --- |")
    for name, step in rows:
        print(f"| {name} | {step:.3e} | {step * m_per_deg * 1000:.4g} |")
    # Loss when a 1e-7 deg receiver value is re-encoded in a binary scale
    for name, step in (("Q8.23 deg", 2.0**-23), ("binary angle 2^32/turn", 360 / 2.0**32)):
        worst = step / 2 * m_per_deg * 1000
        print(f"\nRe-encoding a 1e-7 deg value as {name}: rounding error up to +/-{worst:.2f} mm")


# ----------------------------------------------------------------------------
# Part 2 - method error (formula only, evaluated in double precision)
# ----------------------------------------------------------------------------
def d_sphere_equirect(p, q, R=6378100.0):  # ArduPilot-like (its scaling factor implies R = 6378100 m)
    dlat = math.radians(q[0] - p[0])
    dlon = math.radians(q[1] - p[1]) * math.cos(math.radians((p[0] + q[0]) / 2))
    return R * math.hypot(dlat, dlon)


def d_haversine(p, q, R=6371008.8):
    p1, p2 = math.radians(p[0]), math.radians(q[0])
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(q[1] - p[1]) / 2) ** 2
    return 2 * R * math.asin(math.sqrt(a))


def d_ellip(p, q, phi):
    m, n = radii(phi)
    return math.hypot(m * math.radians(q[0] - p[0]), n * math.cos(phi) * math.radians(q[1] - p[1]))


def d_ellip_mid(p, q):
    return d_ellip(p, q, math.radians((p[0] + q[0]) / 2))


def d_ellip_first(p, q):
    return d_ellip(p, q, math.radians(p[0]))


def ecef(p):
    phi, lam = math.radians(p[0]), math.radians(p[1])
    _, n = radii(phi)
    return (n * math.cos(phi) * math.cos(lam), n * math.cos(phi) * math.sin(lam), n * (1 - E2) * math.sin(phi))


def enu(origin, p):
    phi, lam = math.radians(origin[0]), math.radians(origin[1])
    o, x = ecef(origin), ecef(p)
    dx, dy, dz = x[0] - o[0], x[1] - o[1], x[2] - o[2]
    e = -math.sin(lam) * dx + math.cos(lam) * dy
    n = -math.sin(phi) * math.cos(lam) * dx - math.sin(phi) * math.sin(lam) * dy + math.cos(phi) * dz
    return e, n


def part2():
    print("\n## Part 2 - method error of distance formulas (double precision, max over 24 azimuths), in mm\n")
    methods = [
        ("Sphere R=6378.1 km, flat, cos(mean lat) (ArduPilot-like)", d_sphere_equirect),
        ("Haversine, sphere R=6371.0088 km", d_haversine),
        ("WGS84 radii at first point, flat", d_ellip_first),
        ("WGS84 radii at mid-latitude, flat", d_ellip_mid),
        ("ENU tangent plane via ECEF, horizontal norm", lambda p, q: math.hypot(*enu(p, q))),
    ]
    dists = [10.0, 100.0, 1000.0, 5000.0, 20000.0]
    for lat0 in (0.0, 45.0, 60.0):
        print(f"\nLatitude {lat0:g} deg\n")
        print("| Method | " + " | ".join(f"{d:g} m" for d in dists) + " |")
        print("| --- |" + " --- |" * len(dists))
        for name, fn in methods:
            cells = []
            for d in dists:
                worst = 0.0
                for az in range(0, 360, 15):
                    r = G.Direct(lat0, 9.0, az, d)
                    p, q = (lat0, 9.0), (r["lat2"], r["lon2"])
                    worst = max(worst, abs(fn(p, q) - karney(p, q)))
                cells.append(f"{worst * 1000:.3g}")
            print(f"| {name} | " + " | ".join(cells) + " |")


# ----------------------------------------------------------------------------
# Part 2b - planar local frames: in-plane distance between two projected points
# ----------------------------------------------------------------------------
def proj_equirect_fixed(origin, p):
    phi = math.radians(origin[0])
    m, n = radii(phi)
    return n * math.cos(phi) * math.radians(p[1] - origin[1]), m * math.radians(p[0] - origin[0])


def proj_second_order(origin, p):
    phi = math.radians(origin[0])
    m, n = radii(phi)
    s, c = math.sin(phi), math.cos(phi)
    w2 = 1 - E2 * s * s
    m1 = 3 * A * (1 - E2) * E2 * s * c / w2**2.5  # dM/dphi
    dphi, dlam = math.radians(p[0] - origin[0]), math.radians(p[1] - origin[1])
    e = n * c * dlam - m * s * dphi * dlam
    nn = m * dphi + 0.5 * m1 * dphi * dphi + 0.5 * n * s * c * dlam * dlam
    return e, nn


def random_point(origin, half, rng):
    e, n = rng.uniform(-half, half), rng.uniform(-half, half)
    r = G.Direct(origin[0], origin[1], math.degrees(math.atan2(e, n)), math.hypot(e, n))
    return r["lat2"], r["lon2"]


def part2b():
    print("\n## Part 2b - planar local frame: |planar distance - geodesic| between two projected points, max in mm\n")
    rng = random.Random(1)
    projs = [
        ("Equirectangular, fixed scale at origin", proj_equirect_fixed),
        ("Second-order series at origin", proj_second_order),
        ("True ENU tangent plane (via ECEF)", enu),
    ]
    boxes = [200.0, 1000.0, 5000.0, 20000.0]
    for lat0 in (0.0, 45.0, 60.0):
        origin = (lat0, 9.0)
        print(f"\nLatitude {lat0:g} deg\n")
        print("| Projection | " + " | ".join(f"box {b:g} m" for b in boxes) + " |")
        print("| --- |" + " --- |" * len(boxes))
        samples = {b: [(random_point(origin, b / 2, rng), random_point(origin, b / 2, rng)) for _ in range(300)] for b in boxes}
        for name, fn in projs:
            cells = []
            for b in boxes:
                worst = 0.0
                for p, q in samples[b]:
                    a, c = fn(origin, p), fn(origin, q)
                    worst = max(worst, abs(math.hypot(a[0] - c[0], a[1] - c[1]) - karney(p, q)))
                cells.append(f"{worst * 1000:.3g}")
            print(f"| {name} | " + " | ".join(cells) + " |")


# ----------------------------------------------------------------------------
# Part 3 - arithmetic error of complete calculation chains
# ----------------------------------------------------------------------------
def chk64(x):
    assert -INT64 <= x < INT64, "int64 overflow"
    return x


def chk32(x):
    assert -INT32 <= x < INT32, "int32 overflow"
    return x


def rshift_round(x, s):
    if s <= 0:
        return chk64(x << -s)
    return (chk64(x) + (1 << (s - 1))) >> s


class FixedFrame:
    """Scale factors at an origin latitude, with Taylor terms, in integers.

    Inputs: latitude/longitude in integer units of `unit_deg` degrees.
    Output: East/North deltas in integer units of 2^-out_frac mm.
    Storage is int32, intermediates are int64.
    """

    def __init__(self, lat0_units, unit_deg, out_frac):
        self.lat0 = lat0_units
        self.out_frac = out_frac
        ur = unit_deg * math.pi / 180
        so = 1000.0 * (1 << out_frac)
        phi = lat0_units * unit_deg * math.pi / 180
        m, n = radii(phi)
        s, c = math.sin(phi), math.cos(phi)
        w2 = 1 - E2 * s * s
        m1 = 3 * A * (1 - E2) * E2 * s * c / w2**2.5  # dM/dphi
        kn, ke = m * ur * so, n * c * ur * so  # output units per input unit
        kn1 = m1 * ur * ur * so  # d(kn)/d(lat unit)
        ke1 = -m * s * ur * ur * so  # d(N cos phi)/dphi = -M sin phi
        ke2 = -0.5 * (m1 * s + m * c) * ur**3 * so
        kq = 0.5 * n * s * c * ur * ur * so  # north term in dlon^2 (second-order projection)

        def shift_for(v):
            return 62 if v == 0 else int(math.floor(math.log2((INT32 - 1) / abs(v))))

        self.s0 = min(shift_for(kn), shift_for(ke))
        self.kn0 = chk32(round(kn * 2.0**self.s0))
        self.ke0 = chk32(round(ke * 2.0**self.s0))
        self.s1n = min(shift_for(kn1 * 2.0**self.s0), 62)
        self.kn1 = chk32(round(kn1 * 2.0 ** (self.s0 + self.s1n)))
        self.s1e = min(shift_for(ke1 * 2.0**self.s0), 62)
        self.ke1 = chk32(round(ke1 * 2.0 ** (self.s0 + self.s1e)))
        self.s2e = shift_for(ke2 * 2.0 ** (self.s0 + 31))
        self.ke2 = chk32(round(ke2 * 2.0 ** (self.s0 + 31 + self.s2e)))
        self.sq = shift_for(kq * 2.0 ** (self.s0 + 31))
        self.kq = chk32(round(kq * 2.0 ** (self.s0 + 31 + self.sq)))

    def scales(self, d):
        """Scale factors at latitude offset d (input units) from the origin."""
        d = chk32(d)
        kn = self.kn0 + rshift_round(self.kn1 * d, self.s1n)
        ke = self.ke0 + rshift_round(self.ke1 * d, self.s1e) + rshift_round(self.ke2 * ((d * d) >> 31), self.s2e)
        return chk32(kn), chk32(ke)

    def delta(self, a, b):
        """East/North from a to b using scale factors at their mid-latitude."""
        dlat, dlon = chk32(b[0] - a[0]), chk32(b[1] - a[1])
        kn, ke = self.scales(((a[0] - self.lat0) + (b[0] - self.lat0)) >> 1)
        return rshift_round(dlon * ke, self.s0), rshift_round(dlat * kn, self.s0)

    def distance_mm(self, a, b):
        e, n = self.delta(a, b)
        return math.isqrt(chk64(e * e + n * n)) / (1 << self.out_frac)

    def project(self, p):
        """Second-order tangent-plane coordinates of p relative to the origin point."""
        dlat, dlon = chk32(p[0] - self.lat0), chk32(p[1] - self.lon0)
        ke = self.ke0 + rshift_round(self.ke1 * dlat, self.s1e)
        kn = self.kn0 + rshift_round(self.kn1 * (dlat >> 1), self.s1n)
        e = rshift_round(dlon * ke, self.s0)
        n = rshift_round(dlat * kn, self.s0) + rshift_round(
            rshift_round(self.kq * ((dlon * dlon) >> 31), self.sq), self.s0
        )
        return e, n


def chain_f32_haversine(a, b):
    """float32 degrees storage + Haversine in float32 (the skeleton's original design)."""
    k = f32(math.pi / 180)
    la, lo, lb, lob = f32(a[0]), f32(a[1]), f32(b[0]), f32(b[1])
    sp = np.sin((lb - la) * k / f32(2))
    sl = np.sin((lob - lo) * k / f32(2))
    h = sp * sp + np.cos(la * k) * np.cos(lb * k) * sl * sl
    return float(f32(2) * f32(6371000.0) * np.arcsin(np.sqrt(h)))


def chain_i32_f32_sphere(a, b):
    """int32 1e-7 deg storage, float32 maths on a sphere (ArduPilot style)."""
    dlat = f32(b[0] - a[0])
    scale = np.cos(f32((a[0] + b[0]) // 2) * f32(1.0e-7 * math.pi / 180))
    dlng = f32(b[1] - a[1]) * scale
    return float(np.sqrt(dlat * dlat + dlng * dlng) * f32(0.011131884502145034))


def chain_int_f32_ellip(a, b, unit_deg):
    """Integer storage, float32 maths, WGS84 radii at mid-latitude."""
    ur = f32(unit_deg * math.pi / 180)
    phi = f32((a[0] + b[0]) // 2) * ur
    s, c = np.sin(phi), np.cos(phi)
    w2 = f32(1) - f32(E2) * s * s
    w = np.sqrt(w2)
    m, n = f32(A * (1 - E2)) / (w2 * w), f32(A) / w
    dn = f32(b[0] - a[0]) * ur * m
    de = f32(b[1] - a[1]) * ur * n * c
    return float(np.sqrt(dn * dn + de * de))


def chain_int_f64_ellip(a, b, unit_deg):
    return d_ellip_mid((a[0] * unit_deg, a[1] * unit_deg), (b[0] * unit_deg, b[1] * unit_deg))


def stats(errs):
    return max(abs(e) for e in errs), math.sqrt(sum(e * e for e in errs) / len(errs))


def part3():
    print("\n## Part 3 - arithmetic + method error of complete chains vs geodesic of the same inputs, in mm\n")
    rng = random.Random(2)
    lat0 = 45.62
    origin = (lat0, 9.28)
    for box in (5000.0, 20000.0):
        long_pairs = [(random_point(origin, box / 2, rng), random_point(origin, box / 2, rng)) for _ in range(400)]
        short_pairs = []
        for _ in range(400):
            p = random_point(origin, box / 2, rng)
            r = G.Direct(p[0], p[1], rng.uniform(0, 360), 5.0)
            short_pairs.append((p, (r["lat2"], r["lon2"])))
        print(f"\nOrigin {lat0} N, box {box:g} m: (a) pairs anywhere in the box, (b) 5 m segments anywhere in the box\n")
        print("| Chain | (a) max | (a) rms | (b) max | (b) rms |")
        print("| --- | --- | --- | --- | --- |")

        def run(name, quant, unit, fn):
            cells = []
            for pairs in (long_pairs, short_pairs):
                errs = []
                for p, q in pairs:
                    a, b = quant(p), quant(q)
                    if unit is None:
                        ref = karney(p, q)  # float32 storage: compare with the true positions
                    else:
                        ref = karney((a[0] * unit, a[1] * unit), (b[0] * unit, b[1] * unit))
                    errs.append((fn(a, b) - ref) * 1000)
                mx, rms = stats(errs)
                cells += [f"{mx:.3g}", f"{rms:.3g}"]
            print(f"| {name} | " + " | ".join(cells) + " |")

        def q7(p):
            return round(p[0] * 1e7), round(p[1] * 1e7)

        def q9(p):
            return round(p[0] * 1e9), round(p[1] * 1e9)

        run("float32 deg storage, float32 Haversine (vs true position)", lambda p: p, None, chain_f32_haversine)
        run("int32 1e-7 storage, float32 sphere flat (ArduPilot style)", q7, 1e-7, chain_i32_f32_sphere)
        run("int32 1e-7 storage, float32 WGS84 mid-latitude", q7, 1e-7, lambda a, b: chain_int_f32_ellip(a, b, 1e-7))
        run("int32 1e-7 storage, double WGS84 mid-latitude", q7, 1e-7, lambda a, b: chain_int_f64_ellip(a, b, 1e-7))
        for unit, quant, label in ((1e-7, q7, "1e-7"), (1e-9, q9, "1e-9")):
            for frac in (0, 4):
                frame = FixedFrame(quant(origin)[0], unit, frac)
                run(
                    f"{label} deg integers, fixed-point (int64 products), output 1/{1 << frac} mm",
                    quant,
                    unit,
                    lambda a, b, fr=frame: fr.distance_mm(a, b) / 1000,
                )
        # Planar frame in fixed-point (second-order projection around the origin)
        frame = FixedFrame(q9(origin)[0], 1e-9, 4)
        frame.lon0 = q9(origin)[1]

        def planar(a, b, fr=frame):
            pa, pb = fr.project(a), fr.project(b)
            de, dn = pa[0] - pb[0], pa[1] - pb[1]
            return math.isqrt(de * de + dn * dn) / 16 / 1000

        run("1e-9 deg integers, fixed-point second-order planar frame, output 1/16 mm", q9, 1e-9, planar)


# ----------------------------------------------------------------------------
# Part 4 - crossing-time interpolation error at a timing gate
# ----------------------------------------------------------------------------
def part4():
    print("\n## Part 4 - gate crossing: error of the interpolated crossing time, in ms\n")
    rng = random.Random(3)
    centre = (45.62, 9.28)
    cases = []
    for _ in range(2000):
        ag = rng.uniform(0, 360)
        wa, wb = rng.uniform(5, 15), rng.uniform(5, 15)
        ea, eb = G.Direct(*centre, ag, wa), G.Direct(*centre, ag + 180, wb)
        u = rng.uniform(-wb + 1, wa - 1)
        pc = G.Direct(*centre, ag if u >= 0 else ag + 180, abs(u))
        av = ag + 90 + rng.uniform(-40, 40)
        line = G.Line(pc["lat2"], pc["lon2"], av)
        cases.append(((ea["lat2"], ea["lon2"]), (eb["lat2"], eb["lon2"]), line, rng.random()))

    def cross(a, b, p):
        return (b[1] - a[1]) * (p[0] - a[0]) - (b[0] - a[0]) * (p[1] - a[1])

    reps = [
        ("no quantisation (double): method floor", lambda p: p, False),
        ("float32 degrees", lambda p: (float(f32(p[0])), float(f32(p[1]))), False),
        ("int32 1e-7 deg, exact int64 cross products", lambda p: (round(p[0] * 1e7), round(p[1] * 1e7)), True),
        ("1e-9 deg integers, exact int64 cross products", lambda p: (round(p[0] * 1e9), round(p[1] * 1e9)), True),
    ]
    print("| Representation | Speed | Rate | rms | max | undetected |")
    print("| --- | --- | --- | --- | --- | --- |")
    for speed, rate in ((50.0, 10.0), (50.0, 25.0), (15.0, 10.0)):
        dt = 1.0 / rate
        for name, quant, integer in reps:
            errs, missed = [], 0
            for a, b, line, frac in cases:
                tc = frac * dt  # true crossing time, between the samples at t=0 and t=dt
                qa, qb = quant(a), quant(b)
                side = []
                for k in (-1, 0, 1, 2):  # four consecutive fixes around the crossing
                    pos = line.Position(speed * (k * dt - tc))
                    side.append(cross(qa, qb, quant((pos["lat2"], pos["lon2"]))))
                t = None
                for i in range(3):
                    o1, o2 = side[i], side[i + 1]
                    if (o1 < 0 <= o2) or (o1 > 0 >= o2):
                        t0 = (i - 1) * dt
                        if integer:
                            chk64(o1), chk64(o2)
                            dt_us = round(dt * 1e6)
                            num, den = chk64(dt_us * o1), o1 - o2
                            if den < 0:
                                num, den = -num, -den
                            t = t0 + ((2 * num + den) // (2 * den)) / 1e6  # rounded integer division, microseconds
                        else:
                            t = t0 + dt * o1 / (o1 - o2)
                        break
                if t is None:
                    missed += 1
                    continue
                errs.append((t - tc) * 1000)
            mx, rms = stats(errs) if errs else (float("nan"), float("nan"))
            print(f"| {name} | {speed * 3.6:g} km/h | {rate:g} Hz | {rms:.3g} | {mx:.3g} | {missed} |")


# ----------------------------------------------------------------------------
# Part 5 - CORDIC accuracy for the one-off trigonometry at origin setup
# ----------------------------------------------------------------------------
def cordic_sincos(theta, frac, iters):
    gain = 1.0
    for i in range(iters):
        gain *= math.sqrt(1 + 2.0 ** (-2 * i))
    x, y, z = round((1 << frac) / gain), 0, theta
    for i in range(iters):
        t = round(math.atan(2.0**-i) * (1 << frac))
        if z >= 0:
            x, y, z = x - (y >> i), y + (x >> i), z - t
        else:
            x, y, z = x + (y >> i), y - (x >> i), z + t
    return y, x


def part5():
    print("\n## Part 5 - fixed-point CORDIC sin/cos, max absolute error over [-90, +90] deg\n")
    print("| Variant | Iterations | Max abs error | Equivalent bits |")
    print("| --- | --- | --- | --- |")
    rng = random.Random(4)
    angles = [rng.uniform(-math.pi / 2, math.pi / 2) for _ in range(4000)]
    for name, frac, iters in (("32-bit accumulators, Q2.30", 30, 30), ("64-bit accumulators, Q2.61", 61, 40), ("64-bit accumulators, Q2.61", 61, 50)):
        worst = 0.0
        for a in angles:
            tq = round(a * (1 << frac))
            s, c = cordic_sincos(tq, frac, iters)
            ref = tq / (1 << frac)
            worst = max(worst, abs(s / (1 << frac) - math.sin(ref)), abs(c / (1 << frac) - math.cos(ref)))
        print(f"| {name} | {iters} | {worst:.2e} | {-math.log2(worst):.1f} |")
    print("\nRequirement: an error d in cos(lat0) shifts an East offset L by L*d/cos(lat0).")
    for lat in (45.0, 60.0):
        need = 0.1e-3 / 5000 * math.cos(math.radians(lat))
        print(f"For 0.1 mm over 5 km at {lat:g} deg: d < {need:.1e} ({-math.log2(need):.1f} bits)")


if __name__ == "__main__":
    parts = {"1": part1, "2": part2, "2b": part2b, "3": part3, "4": part4, "5": part5}
    for key in sys.argv[1:] or parts:
        parts[key]()
