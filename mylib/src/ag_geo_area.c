/**
 * @file ag_geo_area.c
 * @brief ag_geo_coord library - rectangles and polygons
 */

#include "ag_geo_coord.h"
#include "ag_geo_coord_internal.h"

/*============================================================================*/
/* RECTANGLES                                                                 */
/*============================================================================*/

ag_geo_coord_result_t ag_geo_rect_init(ag_geo_rect_t* rect) {
	if (rect == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	(void)ag_geo_point_init(&rect->corner_a);
	(void)ag_geo_point_init(&rect->corner_c);
	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_rect_set(ag_geo_rect_t* rect, const ag_geo_point_t* corner_a,
									  const ag_geo_point_t* corner_c) {
	ag_geo_rect_t candidate;

	if ((rect == NULL) || (corner_a == NULL) || (corner_c == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	if (!ag_geo_valid(corner_a) || !ag_geo_valid(corner_c)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}

	/* Both corners are read before the rectangle is written: they may be its own */
	candidate.corner_a = *corner_a;
	candidate.corner_c = *corner_c;
	*rect = candidate;
	return AG_GEO_COORD_SUCCESS;
}

bool ag_geo_rect_is_valid(const ag_geo_rect_t* rect) {
	return (rect != NULL) && ag_geo_valid(&rect->corner_a) && ag_geo_valid(&rect->corner_c);
}

ag_geo_coord_result_t ag_geo_rect_contains(const ag_geo_rect_t* rect, const ag_geo_point_t* point, bool* inside) {
	ag_geo_deg_t south;
	ag_geo_deg_t north;
	int64_t span;
	int64_t offset;

	if ((rect == NULL) || (point == NULL) || (inside == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	if (!ag_geo_rect_is_valid(rect) || !ag_geo_valid(point)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}

	if (rect->corner_a.lat <= rect->corner_c.lat) {
		south = rect->corner_a.lat;
		north = rect->corner_c.lat;
	} else {
		south = rect->corner_c.lat;
		north = rect->corner_a.lat;
	}

	/* Longitudes are compared as offsets from the first corner, the short way around */
	span = ag_geo_lon_diff(rect->corner_a.lon, rect->corner_c.lon);
	offset = ag_geo_lon_diff(rect->corner_a.lon, point->lon);

	*inside = (point->lat >= south) && (point->lat <= north) &&
			  ((span >= 0) ? ((offset >= 0) && (offset <= span)) : ((offset <= 0) && (offset >= span)));
	return AG_GEO_COORD_SUCCESS;
}

/*============================================================================*/
/* POLYGONS                                                                   */
/*============================================================================*/

/** True when zero lies between two values, ends included */
static bool spans_zero(int32_t first, int32_t second) {
	return ((first <= 0) && (second >= 0)) || ((first >= 0) && (second <= 0));
}

ag_geo_coord_result_t ag_geo_polygon_contains(const ag_geo_point_t* vertices, size_t count, const ag_geo_point_t* point,
											  bool* inside) {
	bool odd = false;
	int32_t prev_lat;
	int32_t prev_lon;

	if ((vertices == NULL) || (point == NULL) || (inside == NULL) || (count < 3U)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	if (!ag_geo_valid(point)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	for (size_t i = 0; i < count; i++) {
		if (!ag_geo_valid(&vertices[i])) {
			return AG_GEO_COORD_ERROR_INVALID_COORD;
		}
	}
	if (!ag_geo_offset(point, &vertices[count - 1U], AG_GEO_COORD_LINE_RANGE, &prev_lat, &prev_lon)) {
		return AG_GEO_COORD_ERROR_OUT_OF_RANGE;
	}

	/* Count the edges met by a ray going East from the point. Vertices are taken
	 * relative to the point, so the ray is the positive half of the longitude axis. */
	for (size_t i = 0; i < count; i++) {
		int32_t lat;
		int32_t lon;
		int64_t product;

		if (!ag_geo_offset(point, &vertices[i], AG_GEO_COORD_LINE_RANGE, &lat, &lon)) {
			return AG_GEO_COORD_ERROR_OUT_OF_RANGE;
		}

		/* Zero when the point is on the line through the edge */
		product = ag_fixedpoint_mul_s32(prev_lon, lat) - ag_fixedpoint_mul_s32(lon, prev_lat);
		if ((product == 0) && spans_zero(lat, prev_lat) && spans_zero(lon, prev_lon)) {
			*inside = true; /* on the border */
			return AG_GEO_COORD_SUCCESS;
		}

		/* The edge meets the axis when its ends are on opposite sides of it, and
		 * meets the ray when that happens at a positive longitude */
		if (((lat > 0) != (prev_lat > 0)) && ((product > 0) == (lat > prev_lat))) {
			odd = !odd;
		}
		prev_lat = lat;
		prev_lon = lon;
	}

	*inside = odd;
	return AG_GEO_COORD_SUCCESS;
}
