/**
 * @file ag_geo_line.c
 * @brief ag_geo_coord library - lines and crossings
 *
 * All tests use the sign of a cross product of coordinate differences. The sign
 * does not change when the two axes are scaled by different positive factors,
 * so latitude and longitude differences are used as they are, without
 * converting them to lengths: the products are exact in 64 bits.
 */

#include "ag_geo_coord.h"
#include "ag_geo_coord_internal.h"

/*============================================================================*/
/* PRIVATE FUNCTIONS                                                          */
/*============================================================================*/

/**
 * @brief Cross product of two vectors given as (longitude, latitude) differences
 *
 * Positive when the second vector points to the left of the first.
 * Each component must be within 2 * AG_GEO_COORD_LINE_RANGE.
 */
static int64_t cross(int32_t a_lon, int32_t a_lat, int32_t b_lon, int32_t b_lat) {
	return ag_fixedpoint_mul_s32(a_lon, b_lat) - ag_fixedpoint_mul_s32(a_lat, b_lon);
}

/** Direction of a line as offsets from its first end, with all the checks */
static ag_geo_coord_result_t line_direction(const ag_geo_line_t* line, int32_t* dlat, int32_t* dlon) {
	if (!ag_geo_valid(&line->a) || !ag_geo_valid(&line->b)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	if (!ag_geo_offset(&line->a, &line->b, AG_GEO_COORD_LINE_RANGE, dlat, dlon)) {
		return AG_GEO_COORD_ERROR_OUT_OF_RANGE;
	}
	if ((*dlat == 0) && (*dlon == 0)) {
		return AG_GEO_COORD_ERROR_DEGENERATE;
	}
	return AG_GEO_COORD_SUCCESS;
}

/** Offsets of a point from the first end of a line, with all the checks */
static ag_geo_coord_result_t line_offset(const ag_geo_line_t* line, const ag_geo_point_t* point, int32_t* dlat,
										 int32_t* dlon) {
	if (!ag_geo_valid(point)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	if (!ag_geo_offset(&line->a, point, AG_GEO_COORD_LINE_RANGE, dlat, dlon)) {
		return AG_GEO_COORD_ERROR_OUT_OF_RANGE;
	}
	return AG_GEO_COORD_SUCCESS;
}

/*============================================================================*/
/* PUBLIC FUNCTIONS                                                           */
/*============================================================================*/

ag_geo_coord_result_t ag_geo_line_init(ag_geo_line_t* line) {
	if (line == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	(void)ag_geo_point_init(&line->a);
	(void)ag_geo_point_init(&line->b);
	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_line_set(ag_geo_line_t* line, const ag_geo_point_t* a, const ag_geo_point_t* b) {
	ag_geo_line_t candidate;
	ag_geo_coord_result_t result;
	int32_t dlat;
	int32_t dlon;

	if ((line == NULL) || (a == NULL) || (b == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	candidate.a = *a;
	candidate.b = *b;
	result = line_direction(&candidate, &dlat, &dlon);
	if (result == AG_GEO_COORD_SUCCESS) {
		*line = candidate;
	}
	return result;
}

bool ag_geo_line_is_valid(const ag_geo_line_t* line) {
	int32_t dlat;
	int32_t dlon;

	return (line != NULL) && (line_direction(line, &dlat, &dlon) == AG_GEO_COORD_SUCCESS);
}

ag_geo_coord_result_t ag_geo_line_side(const ag_geo_line_t* line, const ag_geo_point_t* point, ag_geo_side_t* side) {
	ag_geo_coord_result_t result;
	int32_t line_lat;
	int32_t line_lon;
	int32_t lat;
	int32_t lon;
	int64_t product;

	if ((line == NULL) || (point == NULL) || (side == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	result = line_direction(line, &line_lat, &line_lon);
	if (result == AG_GEO_COORD_SUCCESS) {
		result = line_offset(line, point, &lat, &lon);
	}
	if (result != AG_GEO_COORD_SUCCESS) {
		return result;
	}

	product = cross(line_lon, line_lat, lon, lat);
	*side = (product > 0) ? AG_GEO_SIDE_LEFT : ((product < 0) ? AG_GEO_SIDE_RIGHT : AG_GEO_SIDE_ON);
	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_line_crossing(const ag_geo_line_t* line, const ag_geo_point_t* from,
										   const ag_geo_point_t* to, ag_geo_crossing_t* crossing) {
	ag_geo_coord_result_t result;
	ag_geo_crossing_dir_t direction;
	int32_t line_lat;
	int32_t line_lon;
	int32_t from_lat;
	int32_t from_lon;
	int32_t to_lat;
	int32_t to_lon;
	int32_t path_lat;
	int32_t path_lon;
	int64_t side_from;
	int64_t side_to;
	int64_t side_a;
	int64_t side_b;
	uint64_t before;

	if ((line == NULL) || (from == NULL) || (to == NULL) || (crossing == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	result = line_direction(line, &line_lat, &line_lon);
	if (result == AG_GEO_COORD_SUCCESS) {
		result = line_offset(line, from, &from_lat, &from_lon);
	}
	if (result == AG_GEO_COORD_SUCCESS) {
		result = line_offset(line, to, &to_lat, &to_lon);
	}
	if (result != AG_GEO_COORD_SUCCESS) {
		return result;
	}

	crossing->direction = AG_GEO_CROSSING_NONE;
	crossing->fraction = 0;

	/* The path must start strictly on one side and end on the line or beyond it */
	side_from = cross(line_lon, line_lat, from_lon, from_lat);
	side_to = cross(line_lon, line_lat, to_lon, to_lat);
	if ((side_from > 0) && (side_to <= 0)) {
		direction = AG_GEO_CROSSING_LEFT_TO_RIGHT;
	} else if ((side_from < 0) && (side_to >= 0)) {
		direction = AG_GEO_CROSSING_RIGHT_TO_LEFT;
	} else {
		return AG_GEO_COORD_SUCCESS;
	}

	/* ... and pass between the two ends of the line: seen from the path, they
	 * must be on opposite sides or on the path itself */
	path_lat = to_lat - from_lat;
	path_lon = to_lon - from_lon;
	side_a = cross(path_lon, path_lat, -from_lon, -from_lat);
	side_b = cross(path_lon, path_lat, line_lon - from_lon, line_lat - from_lat);
	if (((side_a > 0) && (side_b > 0)) || ((side_a < 0) && (side_b < 0))) {
		return AG_GEO_COORD_SUCCESS;
	}

	/* The distances of the two fixes from the line are in the ratio of the two products */
	before = ag_fixedpoint_abs_s64(side_from);
	crossing->direction = direction;
	crossing->fraction = ag_fixedpoint_ratio_uq32(before, before + ag_fixedpoint_abs_s64(side_to));
	return AG_GEO_COORD_SUCCESS;
}

uint32_t ag_geo_crossing_offset(const ag_geo_crossing_t* crossing, uint32_t interval) {
	if ((crossing == NULL) || (crossing->direction == AG_GEO_CROSSING_NONE)) {
		return 0;
	}
	return (uint32_t)((ag_fixedpoint_mul_u32(interval, crossing->fraction) + UINT64_C(0x80000000)) >> 32);
}
