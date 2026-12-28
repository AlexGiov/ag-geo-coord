/**
 * @file ag_geo_coord.c
 * @brief ag_geo_coord library - points and result codes
 */

#include "ag_geo_coord.h"

#include "ag_geo_coord_internal.h"

ag_geo_coord_result_t ag_geo_point_init(ag_geo_point_t* point) {
	if (point == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	point->lat = AG_GEO_COORD_DEG_INVALID;
	point->lon = AG_GEO_COORD_DEG_INVALID;
	point->alt_mm = 0;
	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_point_set(ag_geo_point_t* point, ag_geo_deg_t lat, ag_geo_deg_t lon, int32_t alt_mm) {
	const ag_geo_point_t candidate = {lat, lon, alt_mm};

	if (point == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	if (!ag_geo_valid(&candidate)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	*point = candidate;
	return AG_GEO_COORD_SUCCESS;
}

bool ag_geo_point_is_valid(const ag_geo_point_t* point) { return ag_geo_valid(point); }

const char* ag_geo_coord_get_error_string(ag_geo_coord_result_t result) {
	switch (result) {
		case AG_GEO_COORD_SUCCESS:
			return "Success";
		case AG_GEO_COORD_ERROR_INVALID_PARAM:
			return "Invalid parameter";
		case AG_GEO_COORD_ERROR_OUT_OF_RANGE:
			return "Value out of range";
		case AG_GEO_COORD_ERROR_INVALID_COORD:
			return "Invalid coordinate";
		case AG_GEO_COORD_ERROR_DEGENERATE:
			return "Coincident points";
		default:
			return "Unknown result";
	}
}
