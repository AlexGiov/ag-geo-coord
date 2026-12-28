/**
 * @file test_helpers.h
 * @brief Shared helpers of the ag_geo_coord unit tests
 */

#ifndef TEST_HELPERS_H
#define TEST_HELPERS_H

#include <cmocka.h>
#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "ag_geo_coord.h"
#include "geo_reference_vectors.h"

/** Units of 1e-9 degrees in one ag_geo_deg_t unit */
#define E9_PER_UNIT (INT64_C(1000000000) / AG_GEO_COORD_UNITS_PER_DEG)

/** Coordinate from a value in 1e-9 degrees that is a multiple of 100 */
#define DEG_E9(e9) ((ag_geo_deg_t)(INT64_C(e9) / E9_PER_UNIT))

/** Point from two values in 1e-9 degrees that are multiples of 100 */
#define POINT_E9(lat_e9, lon_e9) ((ag_geo_point_t){DEG_E9(lat_e9), DEG_E9(lon_e9), 0})

static inline ag_geo_point_t ref_to_point(ref_point_t ref) {
	return (ag_geo_point_t){(ag_geo_deg_t)(ref.lat / E9_PER_UNIT), (ag_geo_deg_t)(ref.lon / E9_PER_UNIT), 0};
}

#define ARRAY_COUNT(array) (sizeof(array) / sizeof((array)[0]))

/* One group per source file; each returns the number of failed tests */
int run_point_and_format_tests(void);
int run_frame_tests(void);
int run_line_tests(void);
int run_area_tests(void);

#endif /* TEST_HELPERS_H */
