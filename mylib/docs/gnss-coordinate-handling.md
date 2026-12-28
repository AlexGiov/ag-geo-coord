# GNSS coordinate handling on embedded systems: state of the art

Research note written in December 2026, before the design of `ag_geo_coord`. It records how GNSS
receivers and existing embedded software represent geographic coordinates, measures where
precision is lost, and states what this implies for the library. It does not define the API: the
resulting design, and what it changed, are in [Outcome](#outcome) and in [design.md](design.md).

## Summary

The library targets 32-bit microcontrollers that may have no FPU, and must not be the precision
bottleneck even with centimetre-level RTK receivers. Calculations are local: one race track, a few
kilometres.

Findings:

1. **Receivers deliver scaled integers.** u-blox outputs latitude and longitude as `int32` in
   1e-7 degrees (1.1 cm) plus an optional `int8` in 1e-9 degrees (0.11 mm). 32 bits cannot hold
   more than about 1 cm globally, whatever the scale.
2. **Existing embedded software stores integers but computes in floating point on a sphere.**
   ArduPilot, Betaflight and NeoGPS store `int32` 1e-7 degrees and then switch to `float`.
   RaceCapture stores `float` degrees. PX4 moved to `double` to keep RTK precision.
3. **The errors, largest first**, measured at 45.62° N against a reference geodesic:

   | Source of error | Size |
   | --- | --- |
   | Spherical Earth formulas (Haversine, flat with one radius) | 1.7 to 6.7 m per km |
   | Coordinates stored as 32-bit float degrees | 0.4 to 1.7 m |
   | Local plane with a fixed scale at the origin | 1.1 m across a 5 km area |
   | 1e-7 degree quantisation | 1.1 cm |
   | Arithmetic (32-bit float or fixed-point) on integer differences | below 1 mm over 5 km |

4. **A fixed-point calculation chain reaches the limit of the formula**: 0.27 mm worst case
   between any two points of a 5 km area, using `int32` values and 64-bit products.
5. **A timing gate needs no trigonometry.** Crossing detection and the interpolation fraction are
   exact with 64-bit integer cross products on the raw coordinates.

Implications for the design, detailed in [Implications for the library](#implications-for-the-library):

- Store coordinates as decimal fixed-point degrees, as the receiver sends them, with room for the
  1e-9 degree component.
- Subtract in integers first; never convert an absolute coordinate to floating point.
- Use WGS84 radii of curvature, not a sphere.
- Do the trigonometry once, when a local origin is set.

The largest gain over the state of the art is not fixed-point arithmetic in itself. 32-bit float
arithmetic on integer differences is already accurate to 0.66 mm over 5 km. Fixed-point matters
for three other reasons: an exact gate test, bit-identical results on host and target, and speed
without an FPU. Against the toolchain's software floating point a distance is 2.5 times faster
on a Cortex-M0 and 4 times faster on a Cortex-M3: see
[Measured comparison](#measured-comparison). An optimised floating-point library such as Qfplib
would be about as fast as fixed-point on a Cortex-M0: see
[Qfplib](#qfplib-an-optimised-software-floating-point-library).

## Scope and requirements

| Requirement | Value |
| --- | --- |
| Targets | 32-bit microcontrollers, possibly without FPU; 64-bit host for unit tests |
| Language | C11, no extensions |
| Receivers | Standard (1 to 3 m) up to RTK (1 cm) |
| Scale of calculations | Local: one track, a few km |
| Operations | Gate crossing, crossing-time interpolation, distance, point in area, bearing, distance travelled, conversion from receiver formats |

Resolution and accuracy are different things. A format with 0.1 mm steps does not make a 2 m
receiver more accurate. The requirement here is only that the library adds no error of its own.

## What receivers deliver

### u-blox UBX

Field definitions below come from the `ublox_msgs` ROS message files, which mirror the UBX
interface description [1][2][3][4]. The official interface description was not read directly.

| Message | Field | Type | Unit | Step on the ground |
| --- | --- | --- | --- | --- |
| NAV-PVT | `lat`, `lon` | `int32` | 1e-7 deg | 1.1 cm |
| NAV-PVT | `height`, `hMSL` | `int32` | mm | - |
| NAV-PVT | `hAcc`, `vAcc` | `uint32` | mm | - |
| NAV-PVT | `velN`, `velE`, `velD`, `gSpeed` | `int32` | mm/s | - |
| NAV-PVT | `headMot` | `int32` | 1e-5 deg | - |
| NAV-PVT | `iTOW` | `uint32` | ms (GPS time of week) | - |
| NAV-PVT | `nano` | `int32` | ns (fraction of the UTC second) | - |
| NAV-HPPOSLLH | `lat`, `lon` | `int32` | 1e-7 deg | 1.1 cm |
| NAV-HPPOSLLH | `latHp`, `lonHp` | `int8` | 1e-9 deg, range -99 to +99 | 0.11 mm |
| NAV-HPPOSLLH | `height` + `heightHp` | `int32` + `int8` | mm + 0.1 mm | - |
| NAV-HPPOSLLH | `hAcc`, `vAcc` | `uint32` | 0.1 mm | - |
| NAV-HPPOSECEF | `ecefX/Y/Z` + `Hp` | `int32` + `int8` | cm + 0.1 mm | 0.1 mm |
| NAV-RELPOSNED | `relPosN/E/D` + `HP` | `int32` + `int8` | cm + 0.1 mm | 0.1 mm |

The full-resolution position is `lat * 100 + latHp` in units of 1e-9 degrees. Its range is
±1.8e11, which needs 39 bits including the sign: it does not fit in an `int32`.

Published rates and accuracies, from the datasheets:

| Module | Maximum rate | Horizontal accuracy (CEP) | Source |
| --- | --- | --- | --- |
| NEO-M8N | 10 Hz single constellation, 5 Hz GPS+GLONASS | 2.5 m, 2.0 m with SBAS | [5] |
| NEO-M9N | 25 Hz | 2.0 m | [6] |
| MAX-M10S | 25 Hz single constellation | 1.5 m | [7] |
| ZED-F9P | 25 Hz, 20 Hz with RTK | 1.5 m, 0.01 m + 1 ppm with RTK | [8] |
| ZED-F9R | 30 Hz with RTK in priority mode | 1.5 m, 0.01 m + 1 ppm with RTK | [9] |

### Other formats

| Format | Encoding | Step on the ground | Source |
| --- | --- | --- | --- |
| NMEA 0183 (GGA, RMC, GLL) | ASCII degrees and decimal minutes, `ddmm.mmmm` | 18.5 cm with 4 decimals | [10][11] |
| NMEA 0183, u-blox high-precision mode | Same, 7 decimals of minutes | 0.19 mm | [12] |
| NMEA 2000 PGN 129025 | `int32`, 1e-7 deg | 1.1 cm | [13] |
| NMEA 2000 PGN 129029 | `int64`, 1e-16 deg | far below 1 mm | [13] |
| Racelogic VBOX | Integer, minutes × 100 000, west positive | 1.9 cm | [14] |
| Septentrio SBF PVTGeodetic | `double`, radians | below 1 mm | [15] |
| NovAtel BESTPOS | `double`, degrees | below 1 mm | [16] |

Two consequences for a library that ingests these formats:

- NMEA and VBOX use minutes. Converting to degrees divides by 60, so the result is not exact in a
  decimal scale. In units of 1e-9 degrees the rounding is at most 0.06 mm; in units of 1e-7
  degrees it is up to 5.6 mm.
- Racelogic documents two different encodings in two documents [14][17]. The device manual must
  be checked before decoding a specific VBOX model.

### Time of a fix

`iTOW` identifies the navigation epoch in milliseconds; messages with the same `iTOW` belong to
the same solution [18]. The position is valid at that epoch, not when the bytes arrive on the
serial port. The ZED-F9R datasheet states 15 ms of navigation latency in priority mode [9]; no
general figure was found for other modules. A timing gate must therefore use the epoch of each
fix, and a hardware time pulse if the local clock has to be tied to GNSS time [18].

## How existing software stores and computes

| Project | Storage | Arithmetic | Formula | Source |
| --- | --- | --- | --- | --- |
| ArduPilot | `int32` 1e-7 deg, altitude `int32` cm | `float` or `double` | Flat, sphere of 6378.1 km, cosine of the mean latitude | [19][20][21] |
| PX4 | `double` degrees (was `int32` 1e-7 deg until v1.14) | `double`, results cast to `float` | Azimuthal equidistant projection; Haversine | [22][23][24] |
| MAVLink | `int32` 1e-7 deg | Not prescribed | - | [25] |
| Betaflight | `int32` 1e-7 deg | `float` | Flat approximation, cached cosine | [26] |
| NeoGPS | `int32` 1e-7 deg | Integer differences, then `float` | Flat for close points, else Haversine | [27] |
| TinyGPS++ | Degrees + billionths of a degree + sign | `double` | Great circle, mean radius of 6371.009 km | [28] |
| minmea | Integer value + scale | Accessor returns `float` degrees | - | [29] |
| lwgps | `double` (or `float`) degrees | Same | Haversine | [30] |
| Zephyr | `int64` nanodegrees, altitude mm | Not verified | Distance API in mm | [31] |
| RaceCapture | `float` degrees | `float` | Flat approximation | [32][33] |
| RaceChrono DIY | `int32` 1e-7 deg (wire format) | - | - | [34] |
| Paparazzi | Integer ECEF and local coordinates | `int64` products, floating-point trigonometry | ECEF to local tangent plane | [35] |
| RTKLIB, GeographicLib | `double` | `double` | Ellipsoidal; GeographicLib states errors below 15 nm | [36][37] |

Observations:

- **Integer storage is the norm, integer calculation is not.** NeoGPS says explicitly that it
  subtracts integers before converting to `float` because this "retains precision when points
  are close together" [27]. Paparazzi is the closest to an integer pipeline, but its
  trigonometry is floating point [35].
- **1e-7 degrees has already proved too coarse.** PX4 changed to `double`; its message
  definition says this "allows centimeter level RTK precision" [22]. The related driver change
  reports that rounding to 1e-7 degrees caused "random jerking" on a rover [38]. Zephyr chose
  `int64` nanodegrees [31].
- **MAVLink and RaceChrono cap the resolution at 1e-7 degrees** on the wire, whatever the
  receiver provides [25][34].
- **Embedded code does not use the ellipsoid.** The distance routines inspected in flight
  controllers, parsers and loggers use Haversine or a simple flat approximation; ArduPilot's uses
  a single radius of 6378.1 km [21]. Only the reference libraries are ellipsoidal.

### Lap timing in existing software

| Project | Gate model | Crossing time | Source |
| --- | --- | --- | --- |
| RaceCapture | Circle around a point, with a larger circle to re-arm | Samples interpolated to about 10 Hz, then circle membership | [39] |
| Betaflight GPS lap timer | Circle around a point | Timestamp of the closest received sample | [40] |

Neither intersects the travelled segment with a gate line, and neither computes the crossing
instant between two fixes. The algorithms of Racelogic, AiM, RaceBox and Harry's LapTimer could
not be verified from public sources.

## Candidate representations

| Representation | Step (deg) | Step on the ground | Range | Notes |
| --- | --- | --- | --- | --- |
| `float` degrees | 3.8e-6 to 1.5e-5 | 0.42 to 1.7 m | Global | Step doubles at 64° and at 128° |
| `double` degrees | 2.8e-14 | 3 nm | Global | Software emulation without FPU |
| `int32`, 1e-7 deg | 1e-7 | 11.1 mm | Global | Receiver-native, exact |
| `int32` + `int8`, 1e-9 deg | 1e-9 | 0.11 mm | Global | u-blox layout, awkward to compute with |
| `int64`, 1e-9 deg | 1e-9 | 0.11 mm | Global | Exact for u-blox high precision |
| `int32`, Q8.23 deg | 1.2e-7 | 13.3 mm | Global | Lossy from 1e-7 deg: ±6.6 mm |
| `uint32` binary angle, 2^32 per turn | 8.4e-8 | 9.3 mm | Global, wraps at ±180° | Lossy from 1e-7 deg: ±4.7 mm |
| `uint64` binary angle, 2^64 per turn | 2.0e-17 | below 1 nm | Global, wraps at ±180° | Conversion needs a 64-bit multiply with a wider intermediate |
| `int32` offset from an origin, 1e-9 deg | 1e-9 | 0.11 mm | ±2.1° (±238 km north-south) | Compact for points of one track |

All integer candidates are fixed-point; only the scale differs. Three conclusions:

- **Decimal scales are exact for receiver data, binary scales are not.** Re-encoding a 1e-7
  degree value in a 32-bit binary scale adds up to 4.7 or 6.6 mm of rounding, about half the
  resolution it had.
- **32 bits give about 1 cm globally, whatever the scale** (9.3 to 13.3 mm). Sub-centimetre
  resolution needs more than 32 bits, or coordinates relative to a local origin.
- **The binary angle is not worth its cost here.** Its benefit is the free wrap at ±180°. With a
  decimal scale the same wrap is one comparison and one addition on the longitude difference.

## Calculation methods and their error

All figures in this section are the worst case over the tested directions or point pairs, against
the WGS84 geodesic computed with GeographicLib. See [Method](#method-of-the-numerical-verification).

### Distance between two points

Formula error only, evaluated in double precision, at latitude 45°, in millimetres:

| Method | 10 m | 100 m | 1 km | 5 km | 20 km |
| --- | --- | --- | --- | --- | --- |
| Flat, sphere of 6378.1 km, cosine of mean latitude (ArduPilot constants) | 17 | 168 | 1 680 | 8 440 | 34 000 |
| Haversine, sphere of 6371.0 km | 28 | 279 | 2 790 | 14 000 | 55 800 |
| Flat, WGS84 radii at the first point | 0.003 | 0.29 | 29 | 731 | 11 700 |
| Flat, WGS84 radii at the mid-latitude | <0.001 | <0.001 | 0.001 | 0.17 | 10.8 |
| Tangent plane through ECEF, horizontal norm | <0.001 | <0.001 | 0.004 | 0.51 | 32.9 |

- **A sphere is wrong by 0.17 to 0.67 %.** The error is proportional to distance and depends on
  latitude and direction: 67 mm per 10 m at the equator, 17 mm at 45°, 25 mm at 60° for the
  flat formula. Haversine is no better; its accuracy on a sphere is irrelevant when the Earth is
  not one.
- **The mid-latitude matters.** With radii taken at one end the error is 29 mm at 1 km. At the
  mid-latitude it is 0.001 mm. At 5 km the mid-latitude formula stays below 0.5 mm from the
  equator to 60°.

The mid-latitude formula, with `M` the meridian radius and `N` the prime-vertical radius of
WGS84 at the mean latitude `φm`:

```text
dNorth = M(φm) · Δφ
dEast  = N(φm) · cos(φm) · Δλ
M(φ) = a(1 − e²) / (1 − e² sin²φ)^(3/2)        N(φ) = a / (1 − e² sin²φ)^(1/2)
```

### Planar coordinates around an origin

Some operations want every point of a track in one planar frame. The table gives the error of the
planar distance between two points of a square area centred on the origin, at 45°, in
millimetres:

| Projection | 200 m | 1 km | 5 km | 20 km |
| --- | --- | --- | --- | --- |
| Fixed scale factors at the origin | 2.1 | 63 | 1 120 | 21 700 |
| Second-order series at the origin | <0.001 | 0.003 | 0.29 | 20 |
| True tangent plane through ECEF | <0.001 | 0.002 | 0.21 | 14 |

- **A fixed scale at the origin is only good near the origin or near the equator.** The east-west
  scale changes with latitude, so the error grows roughly with the square of the area size: 1.1 m
  across 5 km at 45°, 2.5 m at 60°, but 0.2 mm at the equator.
- **Three extra terms fix it.** The second-order series stays below 0.8 mm across 5 km up to 60°:

```text
east  = N cosφ0 · Δλ − M sinφ0 · Δφ · Δλ
north = M · Δφ + ½ M′ · Δφ² + ½ N sinφ0 cosφ0 · Δλ²
M′ = dM/dφ = 3a(1 − e²) e² sinφ0 cosφ0 / (1 − e² sin²φ0)^(5/2)
```

Both approaches need `sin φ0` and `cos φ0` only at the origin. For the mid-latitude formula the
scale factors at another latitude follow from a Taylor expansion around the origin, with
`δ = φm − φ0`:

```text
N cosφ at φ0+δ  ≈  N cosφ0 − M sinφ0 · δ − ½ (M′ sinφ0 + M cosφ0) · δ²
M at φ0+δ       ≈  M + M′ · δ
```

## Fixed-point against floating-point arithmetic

Complete calculation chains, from stored coordinates to a distance, around 45.62° N, 9.28° E.
Errors in millimetres against the geodesic between the same stored coordinates. The first row is
compared with the true positions, because there the storage itself loses information.

| Storage | Arithmetic and formula | Any two points in 5 km: max | rms | 5 m segments: max | rms |
| --- | --- | --- | --- | --- | --- |
| `float` degrees | `float`, Haversine on a sphere | 14 000 | 4 770 | 393 | 126 |
| `int32` 1e-7 deg | `float`, flat on a sphere (ArduPilot style) | 8 490 | 3 240 | 8.6 | 5.9 |
| `int32` 1e-7 deg | `float`, WGS84 mid-latitude | 0.66 | 0.19 | 0.001 | <0.001 |
| `int32` 1e-7 deg | `double`, WGS84 mid-latitude | 0.33 | 0.05 | <0.001 | <0.001 |
| 1e-7 deg integers | Fixed-point, output in mm | 1.49 | 0.61 | 1.50 | 0.66 |
| 1e-7 deg integers | Fixed-point, output in 1/16 mm | 0.27 | 0.05 | 0.09 | 0.04 |
| 1e-9 deg integers | Fixed-point, output in 1/16 mm | 0.32 | 0.05 | 0.10 | 0.04 |
| 1e-9 deg integers | Fixed-point second-order planar frame, output in 1/16 mm | 0.32 | 0.08 | 0.13 | 0.05 |

The first row is the design of the skeleton this note replaces: `float` degrees and Haversine
with a mean radius.

- **Fixed-point matches double precision** on long distances (0.27 against 0.33 mm). Both are at
  the limit of the formula, not of the arithmetic.
- **On short segments the fixed-point error is the output step.** With 1/16 mm units the error
  is 0.09 mm; with whole millimetres it is 1.5 mm. The output unit is a design choice.
- **32-bit float arithmetic is not the weak point** when it is applied to integer differences:
  0.66 mm over 5 km, and finer than the fixed-point prototype on short segments. Its drawbacks
  are elsewhere: results that can differ between host and target, a dependency on the software
  floating-point library of the toolchain, and a higher cost without an FPU
  (see [Measured comparison](#measured-comparison)).

The fixed-point prototype works as follows:

- Scale factors are `int32` constants with as many fractional bits as fit, computed once per
  origin, together with the Taylor terms above.
- Coordinate differences are `int32`. Every product is 32 × 32 → 64 bits, followed by a rounding
  right shift.
- A distance takes 7 or 8 such multiplications (7 with the east term in Horner form) and one
  64-bit integer square root. No 64-bit division is needed.

Scale choices compared:

| Aspect | Decimal scale (1e-7, 1e-9 deg) | Binary scale (Q format, binary angle) |
| --- | --- | --- |
| From receiver data | Exact, a copy or one multiply-add | Rounded, needs a multiplication |
| Differences, comparisons | Same cost | Same cost |
| Wrap at ±180° | One comparison and one addition | Free with a binary angle |
| Conversion to metres | Multiply by a scale factor and shift | Same |
| Human-readable in a debugger | Yes | No |

The scale of the stored coordinate does not affect the cost of the calculation: in both cases a
difference is multiplied by a scale factor held in a binary Q format. The decimal scale is
therefore preferable for storage, and binary Q formats belong to the internal scale factors.

## Timing gates

A gate is a line between two points; a crossing happens when two consecutive fixes lie on
opposite sides. With `A`, `B` the gate ends and `P1`, `P2` the fixes, in raw integer coordinates:

```text
o1 = cross(B − A, P1 − A)        o2 = cross(B − A, P2 − A)
crossing        if o1 and o2 have opposite signs
crossing time   t1 + (t2 − t1) · o1 / (o1 − o2)
```

The sign test and the ratio are unchanged by any scaling of the axes. Latitude and longitude
units can therefore be used directly, although they have different lengths on the ground: no
cosine, no conversion to metres. With `int32` differences the cross products are exact in
`int64`.

Error of the interpolated crossing time, for a vehicle on a straight path at constant speed
through a gate 10 to 30 m wide, in milliseconds:

| Coordinates | 180 km/h, 10 Hz: rms | max | 54 km/h, 10 Hz: rms | max |
| --- | --- | --- | --- | --- |
| Unquantised (limit of the method) | <0.001 | <0.001 | <0.001 | 0.001 |
| `float` degrees | 2.3 | 8.9 | 7.2 | 24.5 |
| `int32` 1e-7 deg, integer cross products | 0.07 | 0.24 | 0.23 | 0.75 |
| 1e-9 deg integers, integer cross products | <0.001 | 0.003 | 0.002 | 0.008 |

- **The method itself is accurate to about a microsecond.** Treating the gate and the path as
  straight in latitude and longitude costs nothing at this size.
- **The timing error is the position error divided by the speed.** It grows at low speed. With
  1e-7 degrees the worst case is 0.24 ms at 180 km/h and 0.75 ms at 54 km/h; the results at
  25 Hz are the same.
- **1e-7 degrees is enough for 1 ms timing, not for 0.1 ms.** The high-precision component
  removes the quantisation entirely.
- The test location favours `float`: at 9° E the longitude step is 7 cm. At longitudes beyond
  128° it is 1.7 m at the equator.

Two effects are outside this simulation. Receiver noise dominates with a standard receiver. And a
vehicle that accelerates does not move linearly between fixes: the linear interpolation is off by
up to `a·Δt²/8`, which is 12.5 mm at 10 m/s² and 10 Hz, or 0.25 ms at 180 km/h. At 25 Hz it is
2 mm. This estimate is analytic, not simulated. The receiver's velocity fields could be used to
reduce it.

## Cost on microcontrollers without FPU

| Core | 32 × 32 → 64 multiply | 32-bit divide | Source |
| --- | --- | --- | --- |
| Cortex-M0, M0+ | Not available; 32-bit `MULS` in 1 or 32 cycles | Not available | [41] |
| Cortex-M3 | `UMULL`/`SMULL`, 3 to 5 cycles | `SDIV`/`UDIV`, 2 to 12 cycles | [42] |
| Cortex-M4 | `UMULL`/`SMULL`, 1 cycle | `SDIV`/`UDIV`, 2 to 12 cycles | [43] |
| RISC-V RV32 with M | `MUL` + `MULH`, cycles not specified | `DIV` | [44] |
| RISC-V RV32 without M | Not available | Not available | [44] |

Software floating point of the GCC library on a Cortex-M0, published average cycles per call
[45]:

| Operation | `float` | `double` |
| --- | --- | --- |
| Add | 102 | 168 |
| Multiply | 166 | 377 |
| Divide | 475 | 1 190 |
| Square root | 460 | 1 305 |
| Sine | 3 300 | 5 854 |
| `atan2` | 4 930 | 9 973 |

The same source publishes the figures of its own optimised library: see
[Qfplib](#qfplib-an-optimised-software-floating-point-library).

- **A Haversine in software `double` costs tens of thousands of cycles** on a Cortex-M0 with the
  GCC library: about four sine or cosine calls, a square root and an arctangent. This is an
  estimate from the table, not a measurement.
- **The fixed-point distance needs 7 long multiplications and one integer square root.** On a
  Cortex-M3 or M4 each multiplication is one instruction of 1 to 5 cycles.
- **Cortex-M0 has no long multiply.** The compiler calls a runtime helper for 64-bit products,
  measured below at 76 cycles.
- **A gate test needs 2 long multiplications per fix**, and one 64-bit division only when a
  crossing is detected.

### Measured comparison

The same algorithm was written in C three times: fixed-point with 64-bit products, `float` and
`double`. Each version starts from integer differences, uses origin constants with Taylor terms
and ends with one square root. The code was compiled with the Arm GNU toolchain 14.3 (`-O2`,
software floating point, newlib-nano) and run in an emulator that counts every executed
instruction and charges it the cycle cost given in the Arm manuals [41][42]. See
[Method](#method-of-the-speed-measurement) for the assumptions.

Mean cycles per call:

| Operation | Arithmetic | Cortex-M0 | Cortex-M3 |
| --- | --- | --- | --- |
| Distance | Fixed-point | 1 100 | 300 |
| Distance | `float` | 2 780 | 1 220 |
| Distance | `double` | 5 650 | 2 390 |
| Squared distance, no square root | Fixed-point | 600 | 93 |
| Squared distance, no square root | `float` | 1 880 | 620 |
| Gate side test, once per fix | Fixed-point | 172 | 29 |
| Gate side test, once per fix | `float` | 598 | 220 |
| Crossing time, once per crossing | Fixed-point, 64-bit division | 825 | 133 |
| Crossing time, once per crossing | `float` | 784 | 250 |

Flash size in bytes of each operation with everything it pulls from the libraries (`-Os`):

| Operation | Arithmetic | Cortex-M0 | Cortex-M3 |
| --- | --- | --- | --- |
| Distance | Fixed-point | 852 | 302 |
| Distance | `float` | 4 872 | 2 044 |
| Distance | `double` | 9 464 | 3 124 |
| Gate side test | Fixed-point | 144 | 34 |
| Gate side test | `float` | 2 104 | 1 264 |

Building blocks, mean cycles per call:

| Building block | Cortex-M0 | Cortex-M3 |
| --- | --- | --- |
| 32 × 32 → 64 multiplication | 76 | 7 |
| `float` multiplication | 165 | 46 |
| `double` multiplication | 374 | 85 |
| `float` square root (`sqrtf`) | 909 | 594 |
| 64-bit integer square root, split | 317 | 146 |
| 64-bit integer square root, one bit per iteration | 1 104 | 355 |

- **Fixed-point is faster than the toolchain's software floating point.** For a distance it is
  2.5 times faster than `float` and 5 times faster than `double` on a Cortex-M0, 4 and 8 times
  on a Cortex-M3.
- **The gate test gains the most**: 3.5 times on a Cortex-M0, 7.6 times on a Cortex-M3. It is
  also exact, while the `float` products are rounded to 24 bits.
- **The crossing time is the exception on a Cortex-M0**: the 64-bit division makes it as slow as
  `float`. It runs once per crossing, not once per fix.
- **Fixed-point is also smaller**: 0.9 kB against 4.9 kB for `float` and 9.5 kB for `double` on
  a Cortex-M0. The floating-point size is paid once per application, so it only counts if
  nothing else uses floating point.
- **The integer square root must be chosen with care.** The classic one-bit-per-iteration
  algorithm [46] on 64 bits doubles the cost of a distance on a Cortex-M0, up to 2 200 cycles.
  The split version takes the root of the upper 32 bits and finishes with one 32-bit division.
- **On a Cortex-M0 the multiplications are half the cost of a distance.** There is no long
  multiply instruction, so GCC calls a 64-bit helper: 76 cycles each, 7 per distance. A dedicated
  32 × 32 → 64 routine reduces this: the one later added to `ag-fixedpoint` takes 60 cycles, and
  brings the squared distance from 600 to 418 cycles.
- **An optimised floating-point library changes the picture on a Cortex-M0, not on a
  Cortex-M3.** The comparison above uses what the toolchain provides; see
  [Qfplib](#qfplib-an-optimised-software-floating-point-library) below.

The cycle model agrees with published measurements of the GCC library on a Cortex-M0 for
multiplications: 165 against 166 cycles for `float`, 374 against 377 for `double` [45]. Other
operations differ more (`float` division 504 against 475, addition 134 against 102, square root
909 against 460), probably because of different library versions. For the distance, results with
`-Os` are within 6 % of those with `-O2`.

### Qfplib: an optimised software floating-point library

Qfplib is a family of IEEE 754 floating-point libraries written for Cortex-M cores without FPU
[45][49]. It is the fastest software floating point found in this study, so it is the fairest
opponent for fixed-point. The Raspberry Pi RP2040 includes a version of it [45].

| Library | Core | Precision | Flash, complete library | Licence |
| --- | --- | --- | --- | --- |
| Qfplib-M0-full | Cortex-M0 | Single and double | Below 6 kB | GPL v2 |
| Qfplib-M3 | Cortex-M3 | Single only | Below 12 kB | GPL v2 |

Published average cycles per call [45][49]:

| Operation | Cortex-M0, `float` | Cortex-M0, `double` | Cortex-M3, `float` |
| --- | --- | --- | --- |
| Add | 76 | 94 | 37 |
| Multiply | 62 | 163 | 36 |
| Divide | 83 | 200 | 57 |
| Square root | 67 | 174 | 49 |
| Sine | 584 | 1 624 | 64 |
| `atan2` | 673 | 2 187 | 83 |

Qfplib was not run in this study. The table below sums its published averages for the
floating-point operations of each kernel measured above, next to the measured fixed-point
figures:

| Operation | Floating-point operations | Cortex-M0, Qfplib | Cortex-M0, fixed-point | Cortex-M3, Qfplib | Cortex-M3, fixed-point |
| --- | --- | --- | --- | --- | --- |
| Distance, `float` | 7 multiply, 4 add, 1 square root | about 800 | 1 100 | about 450 | 300 |
| Distance, `double` | Same | about 1 700 | 1 100 | not available | 300 |
| Gate side test, `float` | 2 multiply, 1 subtract | about 200 | 172 | about 110 | 29 |
| Crossing time, `float` | 1 multiply, 1 divide, 1 subtract | about 220 | 825 | about 130 | 133 |

The sums are lower bounds. They leave out the integer-to-float conversions (3 per distance, 2
per gate test), for which no figure is published, and the code around the calls. For the GCC
library the same sum gives about 2 000 cycles for a distance against 2 780 measured.

- **On a Cortex-M0, Qfplib `float` and fixed-point are about equal for a distance.** Fixed-point
  keeps a clear lead only over `double`.
- **On a Cortex-M3 fixed-point stays ahead**: 1.5 times for a distance, about 4 times for the
  gate test. There a long multiplication is a single instruction.
- **Qfplib wins where fixed-point is weakest.** On a Cortex-M0 its square root takes 67 cycles
  against 317 for the split integer square root, and its division makes the crossing time about
  4 times faster than the 64-bit integer division.
- **It does not change the precision findings.** `float` products are still rounded to 24 bits,
  so the gate test is not exact.
- **It comes with constraints.** The licence is GPL v2, not LGPL: using it with non-GPL code
  needs a separate licence from its author [49]. It exists for ARM cores only, so it is not an
    option on a RISC-V target. Qfplib-M3 has no double precision. Qfplib-M0-full
  converts NaNs to infinities and flushes denormals to zero [45].

Qfplib shows that fixed-point is not the only way to be fast without an FPU. An application that
already depends on floating point on a Cortex-M0 gains more from replacing its floating-point
library than from this comparison. For this library the case for fixed-point rests on the exact
gate test, on identical results on every platform, and on having no dependency on a particular
floating-point library.

### Determinism

- The same C code can give different floating-point results on host and target. C11 allows
  intermediate results in a wider format (`FLT_EVAL_METHOD`) and contraction of a multiply and an
  add into one operation (`FP_CONTRACT`) [47]. Library functions such as `sin` are not required
  to be correctly rounded and differ between implementations [48].
- Integer arithmetic on exact-width types gives the same result everywhere, with three rules to
  respect: signed overflow is undefined, right shift of a negative value is
  implementation-defined, and division truncates toward zero [47]. The library must prove its
  ranges; for example the sum of two squared `int32` values can exceed `INT64_MAX`.

### Trigonometry at origin setup

The sine and cosine of the origin latitude are needed once per origin. Accuracy of a fixed-point
CORDIC, over −90° to +90°:

| Variant | Iterations | Maximum error | Good bits |
| --- | --- | --- | --- |
| 32-bit accumulators, Q2.30 | 30 | 1.2e-8 | 26.4 |
| 64-bit accumulators, Q2.61 | 40 | 1.8e-12 | 39.0 |
| 64-bit accumulators, Q2.61 | 50 | 1.8e-15 | 49.0 |

Keeping an east offset of 5 km within 0.1 mm needs the cosine to 26.1 bits at 45° and 26.6 bits
at 60°. A 32-bit CORDIC has no margin. With 64-bit accumulators, which need only additions and
shifts, the margin is more than 12 bits.

## Where the state of the art can be improved

| Hypothesis | Verdict | Evidence |
| --- | --- | --- |
| Keep the receiver's full resolution | Confirmed | 1e-9 deg needs 39 bits; most projects stop at 1e-7 deg; PX4 and Zephyr already moved beyond it |
| Fully fixed-point chain, better than 32-bit float | Confirmed: slightly more precise, clearly faster | 0.27 mm against 0.66 mm over 5 km; 2.5 to 4 times faster for a distance and 3.5 to 7.6 times for the gate test with the toolchain's software floating point; identical results on host and target follow from C integer semantics but were not tested on a target |
| Sub-millimetre local projection over a few km | Confirmed with second-order terms | 0.3 mm across 5 km at 45°, 0.8 mm at 60°; refuted for a fixed scale (1.1 m) |
| Exact gate-crossing predicate | Confirmed | Integer cross products on raw coordinates; method error about 1 µs |
| Binary-angle longitudes | Refuted | Lossy at 32 bits (±4.7 mm); at 64 bits the decimal scale is simpler and equally exact |

Compared with the software inspected, a library built on these results would differ in four
ways: no loss of receiver resolution, an ellipsoid instead of a sphere, no floating point at run
time, and gate lines with an interpolated crossing instant instead of circles.

## Implications for the library

These are inputs for the design, not decisions.

- **Storage**: decimal fixed-point degrees. 1e-7 degrees in `int32` is enough for 1 ms timing;
  1e-9 degrees needs `int64`, or an `int32` offset from a per-track origin.
- **Altitude**: integer millimetres, as the receiver sends it.
- **Differences first**: every calculation starts from an integer difference of coordinates.
- **Earth model**: WGS84 radii of curvature at the origin, plus the Taylor or second-order terms.
- **Origin**: a per-track or per-gate origin holding the precomputed scale factors. Trigonometry
  runs only there, with 64-bit accumulators, or the constants are supplied precomputed.
- **Square root**: a split 64-bit integer square root, and squared distances wherever two
  distances are only compared.
- **Gates**: integer cross products on raw coordinates, with the crossing time as an integer
  ratio.
- **Time**: the epoch of the fix, not the arrival time of the message.
- **`ag-fixedpoint`**: its widest format is Q3.28 on 32 bits, with no 64-bit formats and no
  trigonometry. The chain measured here needs 64-bit products and per-constant shifts, so the
  dependency does not cover it as it stands.

## Outcome

The library was then designed and implemented; [design.md](design.md) describes it. The questions
this study left open were settled as follows:

| Question | Decision |
| --- | --- |
| Storage resolution | 1e-7 or 1e-9 degrees, selected at compile time |
| Unit of lengths | Sixteenths of a millimetre in `int32` |
| Cortex-M0 | A dedicated 32 × 32 → 64 multiplication, enabled by a configuration option of `ag-fixedpoint` |
| Set-up of the origin | On the target, in fixed-point |
| Bearing | Units of 1e-5 degrees, from a fixed-point arctangent accurate to 8.4e-8 degrees |
| Area at full precision | 2.5 km around the origin at 0.1 mm; 20 km at 1.5 mm; 44 km at most |
| Velocity in the crossing interpolation | Not used in the first version |
| `ag-fixedpoint` | Extended with all the arithmetic; `ag_geo_coord` contains only the geography |

The implementation also corrected two points of this study:

- **The mid-latitude formula is not enough at high latitudes.** The tables above stop at 60
  degrees, where its error over 5 km is 0.5 mm; at 85 degrees it is 12 mm. The library adds the
  curvature terms of the Gauss mid-latitude formulas, which bring the error of the formula to
  0.003 mm at every latitude.
- **Altitude was not considered here.** Lengths on the ground grow by 0.16 mm per kilometre for
  every metre of height above the ellipsoid: 1.76 m over 5 km at 2 240 m. The library takes the
  altitude of the origin into account.

The cost of the final library, with these additions and with the checks on its arguments, is
about twice that of the prototype measured in [Measured comparison](#measured-comparison): see
the Cost section of [design.md](design.md).

## Limits of this study

- u-blox fields were taken from mirrors of the interface description, not from the document
  itself.
- The lap-timing algorithms of commercial products were not found in public sources.
- The simulations use noise-free positions and straight paths at constant speed. Chain and gate
  tests use a single location, 45.62° N, 9.28° E.
- The fixed-point chain was prototyped in Python with explicit range checks emulating `int32`
  and `int64`. Its origin constants were computed in double precision; the fixed-point setup was
  assessed only through the CORDIC accuracy test.
- Cycle counts come from an emulator with a cost per instruction, not from silicon. Flash wait
  states, interrupts and the slow multiplier option of the Cortex-M0 are not modelled. Nothing
  was run on a microcontroller, and fixed-point trigonometry was not timed.
- The speed comparison uses the libraries shipped with one toolchain (Arm GNU 14.3,
  newlib-nano). Other toolchains ship different floating-point libraries.
- Qfplib was not run. Its figures are sums of published averages and are lower bounds.
- The following could not be verified: the arithmetic behind Zephyr's distance API, INAV's
  distance routine, an absolute high-precision position message in MAVLink, the binary position
  formats of Unicore and Trimble.

## Method of the numerical verification

The figures were produced with [gnss_error_budget.py](gnss_error_budget.py), using
GeographicLib 2.1 and NumPy 1.26:

```text
pip install geographiclib numpy
python gnss_error_budget.py          # all parts; or name the parts: 1 2 2b 3 4 5
```

- **Reference**: Karney's geodesic on WGS84 as implemented in GeographicLib, with a stated error
  below 15 nm [37].
- **Formula error**: for each start latitude (0°, 45°, 60°) and distance, 24 end points at
  azimuths 15° apart, generated with the direct geodesic problem.
- **Planar frames**: 300 random pairs of points per area size and latitude.
- **Complete chains**: 400 random pairs and 400 random 5 m segments in a square area. 32-bit
  float arithmetic is emulated with NumPy `float32` scalars.
- **Fixed-point**: Python integers, with an assertion on every stored value (`int32`) and every
  intermediate (`int64`), and rounding by add-and-shift.
- **Gates**: 2 000 random gates and paths. The vehicle follows a geodesic through a known point
  of the gate at a known instant, sampled at the receiver rate; four consecutive fixes are
  quantised and tested.
- Random generators use fixed seeds, so the figures are repeatable.

## Method of the speed measurement

The cycle counts and flash sizes were produced with [mcu_speed_bench.py](mcu_speed_bench.py),
which compiles [mcu_speed_bench.c](mcu_speed_bench.c) and runs it in the Unicorn emulator
(Unicorn 2.1, Capstone 5.0, Arm GNU toolchain 14.3.Rel1):

```text
pip install unicorn capstone
python mcu_speed_bench.py --toolchain <folder containing arm-none-eabi-gcc>
```

- **Build**: `-mcpu=cortex-m0` or `-mcpu=cortex-m3`, `-mthumb -mfloat-abi=soft`, `-O2` and
  `-Os`, newlib-nano. Flash sizes come from linking each operation alone with
  `--gc-sections`.
- **Fixed-point kernel**: `int32` coordinates in 1e-7 degrees, Q formats fixed at compile time,
  distance in 1/16 mm. The floating-point kernels use the same constants and return millimetres.
- **Inputs**: 150 random pairs in a 5 km area and 150 random 5 m segments around 45.62° N; 150
  random fixes for the gate test. Distances of both lengths cost the same within 1 %, so the
  tables give the 5 km figures.
- **Checks**: every result is compared with a double-precision evaluation of the same formula;
  the gate test must be exact; both integer square roots are checked against the exact root on
  413 values, including the extremes.
- **Cycle model, Cortex-M0**: single-cycle multiplier; taken branch 3 cycles, `BL` 4,
  load or store 2, `PUSH`/`POP` 1 + N [41].
- **Cycle model, Cortex-M3**: taken branch 3 cycles (pipeline refill of 2), `UMULL`/`SMULL` 4
  (documented 3 to 5), `UDIV`/`SDIV` 7 (documented 2 to 12), load or store 2 [42].

## References

Receivers and formats

1. `ublox_msgs` NavPVT: <https://raw.githubusercontent.com/KumarRobotics/ublox/master/ublox_msgs/msg/NavPVT.msg>
2. `ublox_msgs` NavHPPOSLLH: <https://docs.ros.org/en/noetic/api/ublox_msgs/html/msg/NavHPPOSLLH.html>
3. `ublox_msgs` NavHPPOSECEF: <https://docs.ros.org/en/noetic/api/ublox_msgs/html/msg/NavHPPOSECEF.html>
4. `ublox_msgs` NavRELPOSNED9: <https://raw.githubusercontent.com/KumarRobotics/ublox/master/ublox_msgs/msg/NavRELPOSNED9.msg>
5. u-blox NEO-M8 datasheet: <https://content.u-blox.com/sites/default/files/NEO-M8-FW3_DataSheet_UBX-15031086.pdf>
6. u-blox NEO-M9N datasheet: <https://content.u-blox.com/sites/default/files/NEO-M9N-00B_DataSheet_UBX-19014285.pdf>
7. u-blox MAX-M10S datasheet: <https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf>
8. u-blox ZED-F9P datasheet: <https://content.u-blox.com/sites/default/files/documents/ZED-F9P-01B_DataSheet_UBX-17051259.pdf>
9. u-blox ZED-F9R datasheet: <https://content.u-blox.com/sites/default/files/documents/ZED-F9R-03B_DataSheet_UBX-22024085.pdf>
10. NovAtel GPGGA: <https://docs.novatel.com/OEM7/Content/Logs/GPGGA.htm>
11. NovAtel GPGLL: <https://docs.novatel.com/OEM7/Content/Logs/GPGLL.htm>
12. u-blox interface description (copy hosted by SparkFun): <https://cdn.sparkfun.com/assets/f/7/4/3/5/PM-15136.pdf>
13. CANboat PGN database: <https://canboat.github.io/canboat/canboat.json>
14. Racelogic latitude/longitude calculation note: <https://www.racelogic.co.uk/_downloads/vbox/Application_Notes/Lat_Long_Calculation.pdf>
15. Septentrio PVTGeodetic (ROS driver): <https://docs.ros.org/en/noetic/api/septentrio_gnss_driver/html/msg/PVTGeodetic.html>
16. NovAtel BESTPOS: <https://docs.novatel.com/OEM7/Content/Logs/BESTPOS.htm>
17. Racelogic VB20SL manual: <https://www.racelogic.co.uk/_downloads/vbox/Manuals/Data_Loggers/RLVB20SL_Manual.pdf>
18. u-blox ZED-F9P integration manual: <https://content.u-blox.com/sites/default/files/ZED-F9P_IntegrationManual_UBX-18010802.pdf>

Existing software

19. ArduPilot `Location.h`: <https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_Common/Location.h>
20. ArduPilot `Location.cpp`: <https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_Common/Location.cpp>
21. ArduPilot `definitions.h`: <https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_Math/definitions.h>
22. PX4 `SensorGnss.msg`: <https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/msg/SensorGnss.msg>
23. PX4 pull request 21678: <https://github.com/PX4/PX4-Autopilot/pull/21678>
24. PX4 `geo.cpp`: <https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/src/lib/geo/geo.cpp>
25. MAVLink `GPS_RAW_INT`: <https://raw.githubusercontent.com/mavlink/c_library_v2/master/common/mavlink_msg_gps_raw_int.h>
26. Betaflight `gps.c`: <https://raw.githubusercontent.com/betaflight/betaflight/master/src/main/io/gps.c>
27. NeoGPS `Location.cpp`: <https://raw.githubusercontent.com/SlashDevin/NeoGPS/master/src/Location.cpp>
28. TinyGPS++ header: <https://raw.githubusercontent.com/mikalhart/TinyGPSPlus/master/src/TinyGPS++.h>
29. minmea header: <https://raw.githubusercontent.com/cloudyourcar/minmea/master/minmea.h>
30. lwgps source: <https://raw.githubusercontent.com/majerle/lwgps/master/lwgps/src/lwgps/lwgps.c>
31. Zephyr `navigation.h`: <https://raw.githubusercontent.com/zephyrproject-rtos/zephyr/main/include/zephyr/data/navigation.h>
32. RaceCapture `geopoint.h`: <https://raw.githubusercontent.com/autosportlabs/RaceCapture-Pro_firmware/master/include/gps/geopoint.h>
33. RaceCapture `geopoint.c`: <https://raw.githubusercontent.com/autosportlabs/RaceCapture-Pro_firmware/master/src/gps/geopoint.c>
34. RaceChrono DIY device API: <https://raw.githubusercontent.com/aollin/racechrono-ble-diy-device/master/README.md>
35. Paparazzi `pprz_geodetic_int.c`: <https://github.com/paparazzi/paparazzi/blob/master/sw/airborne/math/pprz_geodetic_int.c>
36. RTKLIB `rtkcmn.c`: <https://raw.githubusercontent.com/tomojitakasu/RTKLIB/master/src/rtkcmn.c>
37. GeographicLib C library: <https://geographiclib.sourceforge.io/html/C/intro.html>
38. PX4-GPSDrivers pull request 132: <https://github.com/PX4/PX4-GPSDrivers/pull/132>
39. RaceCapture `lap_stats.c`: <https://raw.githubusercontent.com/autosportlabs/RaceCapture-Pro_firmware/master/src/lap_stats/lap_stats.c>
40. Betaflight `gps_lap_timer.c`: <https://raw.githubusercontent.com/betaflight/betaflight/master/src/main/fc/gps_lap_timer.c>

Processors, arithmetic and language

41. Arm Cortex-M0 technical reference manual: <https://www.keil.com/dd/docs/datashts/arm/cortex_m0/r0p0/ddi0432c_cortex_m0_r0p0_trm.pdf>
42. Arm Cortex-M3 technical reference manual: <https://www.keil.com/dd/docs/datashts/arm/cortex_m3/r2p0/ddi0337g_cortex_m3_r2p0_trm.pdf>
43. Arm Cortex-M4 technical reference manual: <https://www.keil.com/dd/docs/datashts/arm/cortex_m4/r0p1/ddi0439c_cortex_m4_r0p1_trm.pdf>
44. RISC-V M extension: <https://docs.riscv.org/reference/isa/v20260120/unpriv/m-st-ext.html>
45. Qfplib-M0-full, with GCC comparison: <https://www.quinapalus.com/qfplib-m0-full.html>
46. Linux `int_sqrt.c`: <https://github.com/torvalds/linux/blob/master/lib/math/int_sqrt.c>
47. C11 draft N1570: <https://www.open-std.org/jtc1/sc22/wg14/www/docs/n1570.pdf>
48. glibc, errors in math functions: <https://sourceware.org/glibc/manual/latest/html_node/Errors-in-Math-Functions.html>
49. Qfplib-M3: <https://www.quinapalus.com/qfplib-m3.html>
