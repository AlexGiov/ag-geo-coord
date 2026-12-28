# Agent instructions

`ag_geo_coord`: C library (CMake + CMocka). See `mylib/README.md` (using the library),
`README.md` (developing it), `README_LIBRARY_STRUCTURE.md`, `GIT_WORKFLOW.md`.

## Conventions

- Library lives in `mylib/` (`include/`, `src/`, `config/*.template`); dev-only config in `cfg/`.
  The `mylib/` folder name is fixed: never rename it.
- `project()` in `CMakeLists.txt` and `mylib/CMakeLists.txt` must stay in sync (name + version).
- Configuration macros use the `AG_GEO_COORD_` prefix. Keep `cfg/ag_geo_coord_config.h` and
  `mylib/config/ag_geo_coord_config.h.template` consistent.
- When the public API or the configuration changes, update `mylib/README.md`. It must not link to
  files outside `mylib/`: on `lib-export` they do not exist.
- Build/test: `cmake -DRUN_TESTS=ON -P build.cmake` (Ninja, preset `ucrt64` on Windows).
- CMocka is vendored in `external/cmocka/` (see its `VERSION`); update it only with
  `cmake "-DVERSION=cmocka-<x.y.z>" -P update-cmocka.cmake`, never by hand. In PowerShell
  quote `-D` arguments containing dots.
- `release.cmake` commits, tags and pushes: preview it with `-DDRY_RUN=ON` and run it only with
  the user's go-ahead. The same goes for any git push.
- `lib-export` branch (optional, created when needed) = history of `mylib/` only. If it exists,
  after any commit touching `mylib/` lands on `main`, align it with
  `cmake -DDRY_RUN=ON -P sync-lib-export.cmake` then `cmake -DPUSH=ON -P sync-lib-export.cmake`
  (see `GIT_WORKFLOW.md`). Never merge/pull `main` into `lib-export` and never force-push it.
