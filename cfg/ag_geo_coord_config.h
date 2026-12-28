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
 * @name Behavior
 * @{
 */

/**
 * @def AG_GEO_COORD_DIV_BY_ZERO_RETURN
 * @brief Value returned by divide() when the divisor is 0.
 *
 * For testing, the safe default value of 0 is used.
 */
#define AG_GEO_COORD_DIV_BY_ZERO_RETURN 0

/** @} */

/**
 * @name Diagnostics
 * @{
 */

/**
 * @def AG_GEO_COORD_ENABLE_ASSERTIONS
 * @brief Enable runtime assertions for parameter validation.
 *
 * Enabled during development and testing.
 */
#define AG_GEO_COORD_ENABLE_ASSERTIONS

/**
 * @def AG_GEO_COORD_CHECK_OVERFLOW
 * @brief Enable integer overflow detection in math operations.
 *
 * Disabled for performance during testing.
 */
/* #define AG_GEO_COORD_CHECK_OVERFLOW */

/**
 * @def AG_GEO_COORD_ENABLE_LOGGING
 * @brief Enable internal logging for debugging.
 *
 * Disabled: no logging framework in the test environment.
 */
/* #define AG_GEO_COORD_ENABLE_LOGGING */

/** @} */

#endif /* AG_GEO_COORD_CONFIG_H */
