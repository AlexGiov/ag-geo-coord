# ag_geo_coord

Data structures and functions for handling geographic coordinates based on the WGS84 datum (World Geodetic System 1984), the standard coordinate system used by GPS satellites.

## Usage

> **TODO**: replace the example functions inherited from the template with the real API.

```c
#include "ag_geo_coord.h"

int sum = add(2, 3);          /* 5 */
int quotient = divide(10, 2); /* 5 */
```

The full API is documented in [include/ag_geo_coord.h](include/ag_geo_coord.h).

## Configuration

The library includes `ag_geo_coord_config.h`, which **the application must provide**. Copy
[config/ag_geo_coord_config.h.template](config/ag_geo_coord_config.h.template) to the application's
configuration folder (e.g. `cfg/ag_geo_coord_config.h`) and edit it there.

| Macro | Default | Meaning |
| ----- | ------- | ------- |
| `AG_GEO_COORD_DIV_BY_ZERO_RETURN` | `0` | Value returned by `divide()` when the divisor is 0 |

## Integration

With CMake, set `AG_GEO_COORD_CONFIG_DIR` to the folder containing `ag_geo_coord_config.h`
**before** adding the library, as in the examples below.

### CMake, from a release tag

Requires CMake 3.18+. Replace `vX.Y.Z` with the release to use.

```cmake
include(FetchContent)

set(AG_GEO_COORD_CONFIG_DIR "${CMAKE_SOURCE_DIR}/cfg" CACHE PATH "" FORCE)

FetchContent_Declare(ag_geo_coord
    GIT_REPOSITORY https://github.com/AlexGiov/ag-geo-coord.git
    GIT_TAG        vX.Y.Z
    SOURCE_SUBDIR  mylib
)
FetchContent_MakeAvailable(ag_geo_coord)

target_link_libraries(my_app PRIVATE ag_geo_coord)
```

### CMake, from a copy in the application repository

`<path>` is the folder containing this README.

```cmake
set(AG_GEO_COORD_CONFIG_DIR "${CMAKE_SOURCE_DIR}/cfg" CACHE PATH "" FORCE)
add_subdirectory(<path>)

target_link_libraries(my_app PRIVATE ag_geo_coord)
```

### Without CMake

Compile the files in `src/` and add `include/` and the folder containing `ag_geo_coord_config.h` to
the include path.

The `git subtree` commands to import and update the library are in `GIT_WORKFLOW.md`, in the
library repository.
