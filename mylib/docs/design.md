# Design of ag_geo_coord

How the library is built and why, with its measured accuracy and cost. The choices come from the
research in [gnss-coordinate-handling.md](gnss-coordinate-handling.md); this note records what was
decided and what the implementation added to it.

## Summary

- Coordinates are integers at the resolution of the receiver; lengths are integers in sixteenths
  of a millimetre. No function uses floating point.
- A local frame holds the scale factors of the WGS84 ellipsoid around an origin. Setting it up
  is the only step that needs trigonometry; a distance then takes 14 multiplications and one
  integer square root.
- Distances are within 0.1 mm of the geodesic for points within 2.5 km of the origin, at any
  latitude up to 85 degrees.
- Line tests work on raw latitude and longitude differences with exact 64-bit products.
- All arithmetic primitives belong to the `ag-fixedpoint` library; this library contains only
  the geography.

Two results go beyond the research note:

- **Curvature terms.** The mid-latitude formula studied there loses accuracy towards the poles
  (12 mm over 5 km at 85 degrees). Two correction terms bring the error to 0.003 mm at every
  latitude, before the rounding of the output.
- **Altitude.** Lengths on the ground grow with the height above the ellipsoid: 0.16 mm per
  kilometre for every metre. At 2 240 m this is 1.76 m over 5 km, far more than any other error
  considered. The frame therefore includes the altitude of its origin.

## Responsibilities

| Library | Content |
| ------- | ------- |
| `ag-fixedpoint` | 32 × 32 → 64 bit products, scaled products with rounding, integer square root, ratio of two 64-bit values, sine, cosine, arctangent. No knowledge of geography |
| `ag_geo_coord` | Coordinate types, WGS84 constants, local frame, distance, bearing, lines, areas, travelled distance, receiver formats |

A function belongs to `ag-fixedpoint` if it would make sense in a project without coordinates.
`ag_geo_coord` calls it for every product that needs scaling or a 64-bit result, and uses plain C
only for additions, comparisons and integer divisions by constants.

## Data

| Quantity | Representation | Reason |
| -------- | -------------- | ------ |
| Latitude, longitude | `int32_t` in 1e-7 degrees, or `int64_t` in 1e-9 degrees | Exact copy of receiver data; chosen at compile time with `AG_GEO_COORD_RESOLUTION` |
| Altitude | `int32_t` millimetres above the ellipsoid | As sent by the receiver |
| Length | `int32_t` in 1/16 mm, range ±134 km | A millimetre unit would add up to 1.5 mm of rounding to a distance |
| Bearing | `int32_t` in 1e-5 degrees | The unit of the heading fields of u-blox receivers |
| Position of a crossing | `uint32_t` fraction with 32 fractional bits | Independent of the time unit of the application |

Both resolutions use the same code: every calculation starts from a difference of coordinates,
which is checked against a range and then fits in 32 bits.

A point that has not been set holds a marker outside the valid range, so no separate flag is
needed.

## Local frame

`ag_geo_frame_init()` computes eight coefficients for an origin at latitude φ0 and height h. With
M and N the meridian and prime-vertical radii of curvature of WGS84:

```text
kn0 = M + h                              North scale at the origin
kn1 = dM/dφ                              its change with latitude
ke0 = (N + h) cos φ0                     East scale at the origin
ke1 = −(M + h) sin φ0                    its change with latitude, first order
ke2 = −(dM/dφ sin φ0 + M cos φ0) / 2     second order
kq  = N sin φ0 cos φ0 / 2                northward bend of a parallel
cn  = (2 + sin² φ0) / 24                 curvature of a path, North component
ce  = sin² φ0 / 24                       curvature of a path, East component
```

Each is stored in an `int32_t` with as many fractional bits as its largest value allows; the
formats are in `src/private/ag_geo_coord_internal.h`. The structure is plain data and can be
stored and reloaded.

The set-up runs on the target, in fixed-point:

- Sine and cosine of the latitude come from `ag_fixedpoint_sincos()`, accurate to 9.3e-10.
- M and N are series in x = e² sin² φ0, which is at most 0.0067, so five terms reach 1e-11.
- The constants that multiply them are precomputed integers, checked against their formulas by
  the unit tests.

The resulting scale factors are within 2 units of their last bit, which is 1.3e-9 of their value.

### Path between two points

`ag_geo_frame_delta()` gives the East and North components of the path from one point to another.
With d the offset of their mean latitude from the origin, and Δφ, Δλ their differences:

```text
north = (kn0 + kn1·d) · Δφ · (1 − cn·Δλ²)
east  = (ke0 + ke1·d + ke2·d²) · Δλ · (1 + Δφ²/24 − ce·Δλ²)
```

The first factors are the scale factors at the mean latitude. The last ones are the curvature
terms of the Gauss mid-latitude formulas. Distance is the length of this vector; bearing is its
direction, which is the azimuth of the geodesic at its midpoint.

### Position on a plane

`ag_geo_frame_project()` maps a point to a plane centred on the origin, with Δφ, Δλ its offsets
from the origin:

```text
east  = (ke0 + ke1·Δφ) · Δλ
north = (kn0 + kn1·Δφ/2) · Δφ + kq·Δλ²
```

It serves when many points must share one plane, for example to draw a track. Between two points
`ag_geo_distance()` is more accurate, especially at high latitudes.

## Lines and crossings

A line test compares the signs of cross products of coordinate differences. A sign does not
change when the two axes are scaled by different positive factors, so latitude and longitude
differences are used as they are: no cosine, no conversion to lengths. With differences limited
to 1 degree, every product fits in 64 bits without rounding.

`ag_geo_line_crossing()` reports a crossing when both conditions hold:

1. The path starts strictly on one side of the line and ends on the line or on the other side.
2. The two ends of the line are on opposite sides of the path, or on it.

The first rule assigns a fix that lies exactly on the line to the step that arrives there, so a
sequence of fixes never reports the same crossing twice. The second limits the crossing to the
segment between the two ends, which are included.

The position of the crossing between the two fixes is the ratio of the first product to the sum
of the two, computed by `ag_fixedpoint_ratio_uq32()`. It is a fraction, so the application
applies it to its own time stamps with `ag_geo_crossing_offset()`. The interpolation assumes
constant velocity between the fixes.

## Areas

- A rectangle spans the latitudes of its two corners and the shorter arc of longitude between
  them, so it can straddle the antimeridian.
- A polygon is tested by counting the edges met by a ray going East from the point, with the
  same exact products as the line tests. Points on the border are inside.

## Receiver formats

- u-blox `NAV-PVT` fields are copied. `NAV-HPPOSLLH` fields are stored without loss at 1e-9
  degrees, and rounded into the 1e-7 degree value otherwise.
- An NMEA field is read in place, with any number of decimals of minutes, and rounded to the
  nearest unit. Minutes are sixtieths of a degree, so the conversion is not exact in a decimal
  unit: the rounding is at most 0.06 mm at 1e-9 degrees and 5.6 mm at 1e-7 degrees.
- Message framing and checksums are left to the application.

## Accuracy

Largest errors found by the unit tests. The references do not depend on the library: Karney's
geodesic from GeographicLib, a chord between ECEF positions for heights, and a gnomonic projection
for crossings. The cases cover nine origins from the equator to 84.9 degrees of latitude,
including the southern hemisphere and the antimeridian, and are the same at both resolutions.

| Result | Conditions | Largest error | Limit in the tests |
| ------ | ---------- | ------------- | ------------------ |
| Scale factors `kn0`, `ke0` | Latitudes to ±85 degrees, heights to 4 000 m | 1.6 units of the last bit | 4 units |
| Distance | Both points within 2.5 km of the origin | 0.083 mm | 0.15 mm |
| Distance | Steps of 5 m within 2.5 km of the origin | 0.094 mm | 0.15 mm |
| Distance | Both points within 20 km of the origin | 0.8 mm | 1.5 mm |
| Distance | Origin at 500 to 3 640 m, points up to 1 km apart | 0.084 mm | 0.15 mm |
| Bearing | Steps of 5 m | 0.00047 degrees | 0.0008 degrees |
| Bearing | Paths of 100 m or more | 0.00002 degrees | 0.00005 degrees |
| Distance on the plane | Within 2.5 km of the origin, up to 60 degrees of latitude | 0.39 mm | 1 mm |
| Distance on the plane | Within 2.5 km of the origin, at 75 and 84.9 degrees | 14.5 mm | 20 mm |
| Position of a crossing | Lines to 30 m, steps to 12 m, up to 60 degrees | 1.7e-5 of the step | 3e-5 |
| Position of a crossing | The same, at 79 degrees | 2.8e-5 of the step | 6e-5 |

- **The distance error is now the rounding of the output.** Each component is rounded to 1/32 mm
  and the square root is rounded down. Before rounding, the formulas are within 0.003 mm.
- **The bearing of a short path is limited by the same rounding**: 1/16 mm across 5 m is 0.0007
  degrees.
- **The position of a crossing treats line and path as straight in latitude and longitude.** The
  error grows with their length. On a 12 m step, 1.7e-5 is 0.2 mm, or 1.7 µs at 10 fixes per
  second.

## Cost

Mean cycles per call of the public functions, with all their checks. Modelled from the Arm manuals
with the Arm GNU toolchain 14.3 at `-O2`, as in the research note; not measured on silicon.

| Function | Cortex-M0 | Cortex-M0, split multiply | Cortex-M3 |
| -------- | --------- | ------------------------- | --------- |
| `ag_geo_frame_init`, once per origin | 6 580 | 6 210 | 2 450 |
| `ag_geo_distance` | 1 940 | 1 600 | 625 |
| `ag_geo_distance_squared` | 1 430 | 1 100 | 370 |
| `ag_geo_bearing` | 4 800 | 4 530 | 2 000 |
| `ag_geo_frame_project` | 640 | 550 | 176 |
| `ag_geo_line_side` | 460 | 440 | 222 |
| `ag_geo_line_crossing`, no crossing | 800 | 750 | 348 |
| `ag_geo_line_crossing`, crossing | 1 950 | 1 850 | 549 |

"Split multiply" is `AG_FIXEDPOINT_ENABLE_SPLIT_MUL` of `ag-fixedpoint`, for cores without a long
multiply instruction. At 1e-9 degrees the figures are 2 to 16 % higher, because the differences
are first taken in 64 bits; the set-up of a frame on a Cortex-M0 is 22 % higher.

Flash size in bytes, with everything pulled from `ag-fixedpoint` and the compiler libraries
(`-Os`, unused sections removed):

| Used function | Cortex-M0 | Cortex-M3 |
| ------------- | --------- | --------- |
| `ag_geo_distance` | 1 390 | 800 |
| `ag_geo_line_crossing` | 1 760 | 1 680 |
| `ag_geo_frame_init` | 1 760 | 1 440 |

- **A distance costs about twice the prototype of the research note** (300 cycles on a
  Cortex-M3, 1 100 on a Cortex-M0). The difference is the curvature terms, 7 more products, and
  the checks on the arguments.
- **It is still faster than the floating-point prototype without checks**, which took 1 220
  cycles on a Cortex-M3 and 2 780 on a Cortex-M0 with the library of the toolchain.
- **Most of a line test is checking, not arithmetic**: 222 cycles on a Cortex-M3 against 29 for
  the two products alone. At 25 fixes per second and 20 lines this is still below 1 % of a
  48 MHz Cortex-M0.

## Portability

- C11, no compiler extensions, no floating point, no dynamic memory, no global state.
- Fixed-width integer types throughout. Two behaviours that C leaves to the implementation are
  required and checked at compile time by `ag-fixedpoint`: arithmetic right shift of negative
  values, and modular conversion from unsigned to signed.
- Results depend only on the inputs: the unit tests on a 64-bit host exercise the same integer
  operations as the target. This was not verified by running the tests on a microcontroller.

## Tests

- The same test sources are built twice, at 1e-7 and at 1e-9 degrees.
- Reference cases are generated by `test/tools/gen_reference_vectors.py` in the library
  repository and stored in a header. Their coordinates are multiples of 1e-7 degrees, so they are
  exact at both resolutions.
- The integer constants of the ellipsoid are compared with their formulas, evaluated in extended
  precision on the host.

## Not in this version

- Conversion from local coordinates back to latitude and longitude.
- Use of the receiver's velocity in the interpolation of a crossing. With constant acceleration
  a, linear interpolation is off by up to a·Δt²/8: 12.5 mm at 10 m/s² and 10 fixes per second.
- Slope distances: altitude differences between points are ignored.
- Distances beyond the range of a local frame.
- Parsing of receiver messages, and the Racelogic VBOX format.
