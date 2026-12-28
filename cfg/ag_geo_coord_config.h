/**
 * @file ag_geo_coord_config.h
 * @brief Configuration for ag_geo_coord library (test/development build)
 *
 * This is the actual configuration used when building and testing this library.
 *
 * In a real application, this file would be in the application's cfg/ directory,
 * NOT in the library repository.
 *
 * See config/ag_geo_coord_config.h.template for available options and documentation.
 */

#ifndef AG_GEO_COORD_CONFIG_H
#define AG_GEO_COORD_CONFIG_H

/**
 * @name Coordinates
 * @{
 */

/**
 * @def AG_GEO_COORD_RESOLUTION
 * @brief Resolution of latitude and longitude, as a negative power of ten of a degree
 *
 * Possible values:
 * - 7: units of 1e-7 degrees (about 11 mm on the ground), stored in int32_t.
 *      The native resolution of most receivers (for example u-blox NAV-PVT).
 * - 9: units of 1e-9 degrees (about 0.11 mm), stored in int64_t.
 *      Keeps the high-precision output of RTK receivers (for example u-blox
 *      NAV-HPPOSLLH) without loss. Points take twice the memory.
 *
 * Calculations work on 32-bit differences of coordinates in both cases.
 *
 * @note Default: 7. The unit tests are also built with 9 (see test/CMakeLists.txt).
 */
#ifndef AG_GEO_COORD_RESOLUTION
#define AG_GEO_COORD_RESOLUTION 7
#endif

/** @} */

#endif /* AG_GEO_COORD_CONFIG_H */
