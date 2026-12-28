# ag_geo_coord

Geographic coordinates on the WGS84 ellipsoid for embedded systems, in integer arithmetic.

The library handles GNSS positions on a local scale, such as a race track: distance and bearing
between points, local East/North coordinates, timing lines with the instant of crossing, areas,
travelled distance, and conversion from receiver formats.

- **No floating point.** It runs on microcontrollers without an FPU and gives the same results on
  every platform.
- **No loss of receiver precision.** Coordinates are integers in units of 1e-7 or 1e-9 degrees.
- **Ellipsoid, not sphere.** Distances are within 0.1 mm of the WGS84 geodesic on a few kilometres.
- **Exact line tests.** Whether a timing line was crossed is decided with integer products,
  without rounding.

## Requirements

- A C11 compiler.
- The [ag-fixedpoint](https://github.com/AlexGiov/ag-fixedpoint) library, in a release that
  includes `ag_fixedpoint_math.h`. All the arithmetic of `ag_geo_coord` comes from it.

## Usage

```c
#include "ag_geo_coord.h"

/* Once per track: a local frame around a point at the altitude of the track */
ag_geo_point_t origin;
ag_geo_frame_t frame;
ag_geo_point_from_ubx_pvt(&origin, 456200000, 92800000, 185000); /* 45.62 N, 9.28 E, 185 m */
ag_geo_frame_init(&frame, &origin);

/* The finish line, from its two ends */
ag_geo_point_t left, right;
ag_geo_line_t finish;
ag_geo_point_from_ubx_pvt(&left, 456201200, 92801000, 185000);
ag_geo_point_from_ubx_pvt(&right, 456201200, 92803000, 185000);
ag_geo_line_set(&finish, &left, &right);

/* For every new fix, with the previous one */
ag_geo_crossing_t crossing;
ag_geo_len_t step;

ag_geo_distance(&frame, &previous, &current, &step); /* sixteenths of a millimetre */

if ((ag_geo_line_crossing(&finish, &previous, &current, &crossing) == AG_GEO_COORD_SUCCESS) &&
    (crossing.direction == AG_GEO_CROSSING_LEFT_TO_RIGHT)) {
    /* Instant of the crossing: the time of the previous fix plus a part of the interval */
    lap_time_us = previous_time_us + ag_geo_crossing_offset(&crossing, current_time_us - previous_time_us);
}
```

Every function that can fail returns an `ag_geo_coord_result_t`; `ag_geo_coord_get_error_string()`
describes it. The full API is documented in [include/ag_geo_coord.h](include/ag_geo_coord.h).

| Group | Functions |
| ----- | --------- |
| Points | `ag_geo_point_init`, `ag_geo_point_set`, `ag_geo_point_is_valid` |
| Local frame | `ag_geo_frame_init`, `ag_geo_frame_delta`, `ag_geo_frame_project` |
| Distance and bearing | `ag_geo_distance`, `ag_geo_distance_squared`, `ag_geo_bearing` |
| Lines | `ag_geo_line_init`, `ag_geo_line_set`, `ag_geo_line_is_valid`, `ag_geo_line_side`, `ag_geo_line_crossing`, `ag_geo_crossing_offset` |
| Areas | `ag_geo_rect_init`, `ag_geo_rect_set`, `ag_geo_rect_is_valid`, `ag_geo_rect_contains`, `ag_geo_polygon_contains` |
| Travelled distance | `ag_geo_path_init`, `ag_geo_path_add`, `ag_geo_path_length_mm` |
| Receiver formats | `ag_geo_point_from_ubx_pvt`, `ag_geo_point_from_ubx_hpposllh`, `ag_geo_point_to_ubx`, `ag_geo_deg_from_nmea`, `ag_geo_deg_to_nmea` |

## Units

| Quantity | Type | Unit |
| -------- | ---- | ---- |
| Latitude, longitude | `ag_geo_deg_t` | 1e-7 or 1e-9 degrees, see [Configuration](#configuration) |
| Altitude | `int32_t` | Millimetres above the WGS84 ellipsoid |
| Length | `ag_geo_len_t` | Sixteenths of a millimetre (`ag_geo_len_to_mm()` converts) |
| Bearing | `int32_t` | 1e-5 degrees, clockwise from North, 0 to 35 999 999 |
| Position of a crossing | `uint32_t` | Fraction of the step between two fixes, in units of 2^-32 |

`AG_GEO_COORD_DEG_E7(x)` converts a value in 1e-7 degrees to `ag_geo_deg_t` at either resolution.

## Limits

| Limit | Value |
| ----- | ----- |
| Points used with a local frame | Within 0.4 degrees of latitude and of longitude from its origin (about 44 km north-south) |
| Origin of a local frame | Latitude within ±85 degrees, altitude from -10 km to +100 km |
| Line ends, and points tested against a line or a polygon | Within 1 degree of latitude and of longitude from each other |

Outside these limits the functions return `AG_GEO_COORD_ERROR_OUT_OF_RANGE`.

Lengths are horizontal and refer to the altitude of the origin of the frame, which must be the
height above the ellipsoid (the `height` field of u-blox receivers, not `hMSL`). A height
difference of 1 m changes them by 0.16 mm per kilometre: choose an origin at the typical altitude
of the track.

## Accuracy

Largest errors found by the unit tests against the WGS84 geodesic, at latitudes from the equator
to 84.9 degrees. They are errors of the calculation, to which the error of the receiver adds.

| Result | Conditions | Largest error |
| ------ | ---------- | ------------- |
| Distance | Both points within 2.5 km of the origin | 0.1 mm |
| Distance | Both points within 20 km of the origin | 0.8 mm |
| Distance | Origin at up to 3 640 m of altitude, points up to 1 km apart | 0.1 mm |
| Bearing | Path of 5 m | 0.0005 degrees |
| Bearing | Path of 100 m or more | 0.00002 degrees |
| Distance between two projected points | Within 2.5 km of the origin, up to 60 degrees of latitude | 0.4 mm |
| Distance between two projected points | Within 2.5 km of the origin, at 84.9 degrees of latitude | 14.5 mm |
| Side of a line, crossing or not | Any | Exact |
| Position of a crossing | Line of 30 m, step of 12 m, up to 60 degrees of latitude | 0.002 % of the step |

How the results are obtained, their cost on Cortex-M cores and the reasons of the design are in
[docs/design.md](docs/design.md). The research behind it is in
[docs/gnss-coordinate-handling.md](docs/gnss-coordinate-handling.md).

## Configuration

The library includes `ag_geo_coord_config.h`, which **the application must provide**. Copy
[config/ag_geo_coord_config.h.template](config/ag_geo_coord_config.h.template) to the application's
configuration folder (e.g. `cfg/ag_geo_coord_config.h`) and edit it there.

| Macro | Default | Meaning |
| ----- | ------- | ------- |
| `AG_GEO_COORD_RESOLUTION` | `7` | `7`: coordinates in 1e-7 degrees (11 mm) in `int32_t`. `9`: in 1e-9 degrees (0.11 mm) in `int64_t`, to keep the high-precision output of RTK receivers |

`ag-fixedpoint` has its own configuration file. On cores without a long multiply instruction, such
as Cortex-M0, set its `AG_FIXEDPOINT_ENABLE_SPLIT_MUL` to 1: a distance takes 17 % less time.

## Integration

With CMake, add `ag-fixedpoint` first, and set `AG_FIXEDPOINT_CONFIG_DIR` and
`AG_GEO_COORD_CONFIG_DIR` to the folder containing the two configuration files **before** adding
the libraries, as in the examples below.

### CMake, from a release tag

Requires CMake 3.18+. Replace `vX.Y.Z` with the releases to use.

```cmake
include(FetchContent)

set(AG_FIXEDPOINT_CONFIG_DIR "${CMAKE_SOURCE_DIR}/cfg" CACHE PATH "" FORCE)
set(AG_GEO_COORD_CONFIG_DIR "${CMAKE_SOURCE_DIR}/cfg" CACHE PATH "" FORCE)

FetchContent_Declare(ag_fixedpoint
    GIT_REPOSITORY https://github.com/AlexGiov/ag-fixedpoint.git
    GIT_TAG        vX.Y.Z
    SOURCE_SUBDIR  mylib
)
FetchContent_Declare(ag_geo_coord
    GIT_REPOSITORY https://github.com/AlexGiov/ag-geo-coord.git
    GIT_TAG        vX.Y.Z
    SOURCE_SUBDIR  mylib
)
FetchContent_MakeAvailable(ag_fixedpoint ag_geo_coord)

target_link_libraries(my_app PRIVATE ag_geo_coord)
```

### CMake, from copies in the application repository

`<path>` is the folder containing this README, `<fixedpoint path>` the one of `ag-fixedpoint`.

```cmake
set(AG_FIXEDPOINT_CONFIG_DIR "${CMAKE_SOURCE_DIR}/cfg" CACHE PATH "" FORCE)
set(AG_GEO_COORD_CONFIG_DIR "${CMAKE_SOURCE_DIR}/cfg" CACHE PATH "" FORCE)
add_subdirectory(<fixedpoint path>)
add_subdirectory(<path>)

target_link_libraries(my_app PRIVATE ag_geo_coord)
```

### Without CMake

Compile the files in `src/` together with those of `ag-fixedpoint`. Add to the include path
`include/`, the `include/` folder of `ag-fixedpoint` and the folder containing the two
configuration files. The folder `src/private/` must be on the include path of the library sources
only.

The `git subtree` commands to import and update the library are in `GIT_WORKFLOW.md`, in the
library repository.
