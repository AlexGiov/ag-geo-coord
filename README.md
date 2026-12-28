# ag_geo_coord

Data structures and functions for handling geographic coordinates based on the WGS84 datum (World Geodetic System 1984), the standard coordinate system used by GPS satellites.

**Using the library?** API, configuration and integration are documented in
[mylib/README.md](mylib/README.md). This file is for those who develop it.

## Requirements

- CMake 3.24+ and [Ninja](https://ninja-build.org/)
- GCC: MSYS2 UCRT64 on Windows (`C:\msys64\ucrt64\bin` on `PATH`), system GCC on Linux
- Git; GitHub CLI `gh` only to create GitHub releases

CMocka is vendored in `external/cmocka/`, there is nothing to install.

## Build and test

```bash
cmake -DRUN_TESTS=ON -P build.cmake                 # build and run the tests
cmake -DCLEAN=ON -DRUN_TESTS=ON -P build.cmake      # same, from scratch
```

The tests are built twice from the same sources: `test_ag_geo_coord` with coordinates in 1e-7
degrees, as configured in `cfg/`, and `test_ag_geo_coord_e9` with 1e-9 degrees.

Coverage report (HTML in `coverage/index.html`):

```bash
cmake -DCLEAN=ON -DCOVERAGE=ON -DRUN_TESTS=ON -P build.cmake
cmake -DGENERATE_HTML=ON -P coverage.cmake
```

In VS Code: `Ctrl+Shift+B` builds, `F5` debugs the tests.

### Reference cases

The accuracy tests compare the library with `test/unit/geo_reference_vectors.h`, generated with
GeographicLib. Regenerate it only when the cases must change:

```bash
pip install geographiclib
python test/tools/gen_reference_vectors.py
```

### Developing together with ag-fixedpoint

All the arithmetic lives in the `ag-fixedpoint` library, vendored in `external/ag-fixedpoint/`.
To build against a local checkout of it instead, set `AG_FIXEDPOINT_DIR` to its `mylib/` folder,
for example with a preset in `CMakeUserPresets.json` (not versioned):

```json
{
    "version": 5,
    "configurePresets": [
        {
            "name": "dev-fixedpoint",
            "inherits": "ucrt64",
            "binaryDir": "${sourceDir}/build/dev-fixedpoint",
            "cacheVariables": { "AG_FIXEDPOINT_DIR": "C:/path/to/ag-fixedpoint/mylib" }
        }
    ],
    "buildPresets": [{ "name": "dev-fixedpoint", "configurePreset": "dev-fixedpoint" }]
}
```

```bash
cmake "-DPRESET=dev-fixedpoint" -DRUN_TESTS=ON -P build.cmake
```

## Repository layout

| Path                      | Content                                                            |
| ------------------------- | ------------------------------------------------------------------ |
| `mylib/`                  | The library: the only part delivered to applications (fixed name)  |
| `cfg/`                    | Configuration used to build and test the library here              |
| `test/unit/`              | Unit tests and their reference cases                               |
| `test/tools/`             | Generator of the reference cases                                   |
| `external/ag-fixedpoint/` | The ag-fixedpoint library, a copy of its `mylib/` folder           |
| `external/cmocka/`        | CMocka, updated only with `update-cmocka.cmake`                    |
| `*.cmake`                 | Build, coverage, release and synchronization scripts               |

New source files go in `mylib/src/` and must be listed in `mylib/CMakeLists.txt`; new test files
must be listed in `test/CMakeLists.txt`.
The rationale of the layout is in [README_LIBRARY_STRUCTURE.md](README_LIBRARY_STRUCTURE.md).

## Release

`release.cmake` updates the version, commits, creates the `vX.Y.Z` tag and pushes the tag:

```bash
cmake "-DVERSION=0.1.0" -P release.cmake                    # first release
cmake -DBUMP_VERSION=minor -DDRY_RUN=ON -P release.cmake    # preview the next one
cmake -DBUMP_VERSION=minor -P release.cmake                 # patch | minor | major
```

How to share the library with applications (tags or the optional `lib-export` branch) is
described in [GIT_WORKFLOW.md](GIT_WORKFLOW.md).

---

Created from [c-unit-test-template](https://github.com/AlexGiov/c-unit-test-template)
v3.3.2.
