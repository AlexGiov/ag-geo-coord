/**
 * @file ag_geo_coord.c
 * @brief Implementation of ag_geo_coord library
 */

#include "ag_geo_coord.h"

/* Optional configuration support */
#ifdef __has_include
#if __has_include("ag_geo_coord_config.h")
#include "ag_geo_coord_config.h"
#endif
#endif

/* Default configuration values if not provided by config file */
#ifndef AG_GEO_COORD_DIV_BY_ZERO_RETURN
#define AG_GEO_COORD_DIV_BY_ZERO_RETURN 0
#endif

int add(int a, int b) { return a + b; }

int subtract(int a, int b) { return a - b; }

int multiply(int a, int b) { return a * b; }

int divide(int a, int b) {
	if (b == 0) {
		return AG_GEO_COORD_DIV_BY_ZERO_RETURN; /* Configurable behavior */
	}
	return a / b;
}
