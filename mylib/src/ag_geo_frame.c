/**
 * @file ag_geo_frame.c
 * @brief ag_geo_coord library - local frame, distance, bearing, travelled distance
 *
 * Geometry on the WGS84 ellipsoid around an origin at latitude phi0 and height h.
 * With M and N the meridian and prime-vertical radii of curvature:
 *
 *   North = (M + h) dphi                 East = (N + h) cos(phi) dlambda
 *
 * The scale factors are needed at latitudes near phi0. They are expanded around
 * the origin, with d the offset in latitude:
 *
 *   kn(d) = kn0 + kn1 d                  kn0 ~ M + h,           kn1 ~ dM/dphi
 *   ke(d) = ke0 + ke1 d + ke2 d^2        ke0 ~ (N + h) cos phi, ke1 ~ -(M + h) sin phi,
 *                                        ke2 ~ -(dM/dphi sin phi + M cos phi) / 2
 *
 * M and N come from series in x = e2 sin^2(phi), which is at most 0.0067:
 *
 *   (1 - x)^(-1/2) - 1 = x/2  + 3x^2/8  + 5x^3/16  + 35x^4/128  + 63x^5/256
 *   (1 - x)^(-3/2) - 1 = 3x/2 + 15x^2/8 + 35x^3/16 + 315x^4/128 + 693x^5/256
 *   (1 - x)^(-5/2) - 1 = 5x/2 + 35x^2/8 + 105x^3/16
 *
 * Between two points the path is curved, which the scale factors at the mean
 * latitude do not capture. The Gauss mid-latitude formulas add the missing terms:
 *
 *   North (1 - dlambda^2 (2 + sin^2 phi) / 24)
 *   East  (1 + dphi^2 / 24 - dlambda^2 sin^2 phi / 24)
 *
 * They matter on long paths and towards the poles: without them the error over
 * 5 km is 0.1 mm at 45 degrees of latitude and 12 mm at 85 degrees.
 */

#include "ag_geo_coord.h"
#include "ag_geo_coord_internal.h"

/*============================================================================*/
/* PRIVATE CONSTANTS                                                          */
/*============================================================================*/

/** 1.0 with 30 fractional bits: the format of sines and cosines */
#define Q30_ONE AG_FIXEDPOINT_SINCOS_ONE

/** Number of bearing units in a full turn */
#define BEARING_TURN (UINT32_C(360) * AG_GEO_COORD_BEARING_PER_DEG)

/** Coefficients of (1 - x)^(-1/2) - 1, divided by x, with 31 fractional bits */
static const int32_t series_inv_sqrt[] = {1073741824, 805306368, 671088640, 587202560, 528482304};

/** Coefficients of (1 - x)^(-3/2) - 1, divided by x, with 29 fractional bits */
static const int32_t series_inv_sqrt3[] = {805306368, 1006632960, 1174405120, 1321205760, 1453326336};

/** Coefficients of (1 - x)^(-5/2) - 1, divided by x, with 28 fractional bits */
static const int32_t series_inv_sqrt5[] = {671088640, 1174405120, 1761607680};

/*============================================================================*/
/* PRIVATE FUNCTIONS                                                          */
/*============================================================================*/

/**
 * @brief Evaluate x (c0 + c1 x + c2 x^2 + ...)
 *
 * @param[in] x Argument with 37 fractional bits
 * @param[in] coeff Coefficients, all with the same number of fractional bits
 * @param[in] count Number of coefficients
 * @param[in] shift Bits dropped in the last product: 37 plus the fractional
 *            bits of the coefficients, minus those wanted in the result
 */
static int32_t series(int32_t x, const int32_t* coeff, size_t count, unsigned shift) {
	int32_t sum = coeff[count - 1U];

	for (size_t k = count - 1U; k > 0U; k--) {
		sum = coeff[k - 1U] + (int32_t)ag_fixedpoint_mul_s32_round(x, sum, 37);
	}
	return (int32_t)ag_fixedpoint_mul_s32_round(x, sum, shift);
}

/** value (1 + fraction), with the fraction given with frac_bits fractional bits */
static int32_t scale_up(int32_t value, int32_t fraction, unsigned frac_bits) {
	return value + (int32_t)ag_fixedpoint_mul_s32_round(value, fraction, frac_bits);
}

/** Latitude as a binary angle */
static ag_fixedpoint_turn64_t latitude_angle(ag_geo_deg_t lat) {
#if AG_GEO_COORD_RESOLUTION == 7
	return (ag_fixedpoint_turn64_t)((int64_t)lat * AG_GEO_TURN64_PER_E7);
#else
	return (ag_fixedpoint_turn64_t)(((lat / 100) * AG_GEO_TURN64_PER_E7) + ((lat % 100) * AG_GEO_TURN64_PER_E9));
#endif
}

/** Offsets of a point from the origin of a frame, with all the checks */
static ag_geo_coord_result_t frame_offset(const ag_geo_frame_t* frame, const ag_geo_point_t* point, int32_t* dlat,
										  int32_t* dlon) {
	if (!ag_geo_valid(point)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	if (!ag_geo_offset(&frame->origin, point, AG_GEO_COORD_FRAME_RANGE, dlat, dlon)) {
		return AG_GEO_COORD_ERROR_OUT_OF_RANGE;
	}
	return AG_GEO_COORD_SUCCESS;
}

/*============================================================================*/
/* LOCAL FRAME                                                                */
/*============================================================================*/

ag_geo_coord_result_t ag_geo_frame_init(ag_geo_frame_t* frame, const ag_geo_point_t* origin) {
	int32_t sine;
	int32_t cosine;
	int32_t sin_squared;
	int32_t sin2phi;
	int32_t x;
	int32_t p1;
	int32_t p3;
	int32_t p5;
	int32_t x3;
	int32_t height;
	int32_t value;

	if ((frame == NULL) || (origin == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	if (!ag_geo_valid(origin)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	if ((origin->lat > AG_GEO_COORD_FRAME_LAT_MAX) || (origin->lat < -AG_GEO_COORD_FRAME_LAT_MAX) ||
		(origin->alt_mm < AG_GEO_COORD_FRAME_ALT_MIN_MM) || (origin->alt_mm > AG_GEO_COORD_FRAME_ALT_MAX_MM)) {
		return AG_GEO_COORD_ERROR_OUT_OF_RANGE;
	}

	ag_fixedpoint_sincos(latitude_angle(origin->lat), &sine, &cosine);

	/* x = e2 sin^2(phi) with 37 fractional bits, and sin(2 phi) with 30 */
	sin_squared = (int32_t)ag_fixedpoint_mul_s32_round(sine, sine, 30);
	x = (int32_t)ag_fixedpoint_mul_s32_round(sin_squared, AG_GEO_E2_Q38, 31);
	sin2phi = (int32_t)ag_fixedpoint_mul_s32_round(sine, cosine, 29);

	/* (1 - x)^(-1/2) - 1, (1 - x)^(-3/2) - 1 and (1 - x)^(-5/2) - 1, with 38, 37 and 36 fractional bits */
	p1 = series(x, series_inv_sqrt, sizeof(series_inv_sqrt) / sizeof(series_inv_sqrt[0]), 30);
	p3 = series(x, series_inv_sqrt3, sizeof(series_inv_sqrt3) / sizeof(series_inv_sqrt3[0]), 29);
	p5 = series(x, series_inv_sqrt5, sizeof(series_inv_sqrt5) / sizeof(series_inv_sqrt5[0]), 29);

	frame->origin = *origin;

	/* kn0 = (M + h) u L */
	height = (int32_t)ag_fixedpoint_mul_s32_round(origin->alt_mm, AG_GEO_CH_Q32, 32);
	frame->kn0 = scale_up(AG_GEO_CM, p3, 37) + height;

	/* ke0 = (N + h) cos(phi) u L */
	value = scale_up(AG_GEO_CN, p1, 38) + height;
	frame->ke0 = (int32_t)ag_fixedpoint_mul_s32_round(value, cosine, 30);

	/* kn1 = dM/dphi u^2 L, with dM/dphi = 3/2 a (1 - e2) e2 sin(2 phi) (1 - x)^(-5/2) */
	value = (int32_t)ag_fixedpoint_mul_s32_round(AG_GEO_CM1H, sin2phi, 30);
	frame->kn1 = scale_up(value, p5, 36);

	/* ke1 = -(M + h) sin(phi) u^2 L */
	value = scale_up(AG_GEO_CME, p3, 37) + (int32_t)ag_fixedpoint_mul_s32_round(origin->alt_mm, AG_GEO_CHE_Q32, 32);
	frame->ke1 = -(int32_t)ag_fixedpoint_mul_s32_round(value, sine, 30);

	/* ke2 = -(dM/dphi sin(phi) + M cos(phi)) / 2 u^3 L
	 *     = -1/2 a (1 - e2) cos(phi) ((1 - x)^(-3/2) + 3x (1 - x)^(-5/2)) u^3 L */
	x3 = (int32_t)ag_fixedpoint_shr_round_s64((int64_t)x * 3, 7);
	value = Q30_ONE + (int32_t)ag_fixedpoint_shr_round_s64(p3, 7) + scale_up(x3, p5, 36);
	value = (int32_t)ag_fixedpoint_mul_s32_round(AG_GEO_CK2, value, 30);
	frame->ke2 = -(int32_t)ag_fixedpoint_mul_s32_round(value, cosine, 30);

	/* kq = N sin(phi) cos(phi) / 2 u^2 L = 1/4 a sin(2 phi) (1 - x)^(-1/2) u^2 L */
	frame->kq = (int32_t)ag_fixedpoint_mul_s32_round(scale_up(AG_GEO_CQ, p1, 38), sin2phi, 30);

	/* ce = sin^2(phi) u^2 / 24 and cn = (2 + sin^2(phi)) u^2 / 24 */
	frame->ce = (int32_t)ag_fixedpoint_mul_s32_round(AG_GEO_CD, sin_squared, 30);
	frame->cn = (2 * AG_GEO_CD) + frame->ce;

	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_frame_delta(const ag_geo_frame_t* frame, const ag_geo_point_t* from,
										 const ag_geo_point_t* to, ag_geo_vec_t* delta) {
	ag_geo_coord_result_t result;
	int32_t from_lat;
	int32_t from_lon;
	int32_t to_lat;
	int32_t to_lon;
	int32_t mid;
	int32_t kn;
	int32_t ke;
	int32_t dlat;
	int32_t dlon;
	int32_t north;
	int32_t east;
	int32_t dlat_squared;
	int32_t dlon_squared;
	int32_t corr_north;
	int32_t corr_east;

	if ((frame == NULL) || (from == NULL) || (to == NULL) || (delta == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	result = frame_offset(frame, from, &from_lat, &from_lon);
	if (result == AG_GEO_COORD_SUCCESS) {
		result = frame_offset(frame, to, &to_lat, &to_lon);
	}
	if (result != AG_GEO_COORD_SUCCESS) {
		return result;
	}

	/* Scale factors at the mean latitude of the two points */
	mid = (from_lat + to_lat) / 2;
	kn = frame->kn0 + (int32_t)ag_fixedpoint_mul_s32_round(frame->kn1, mid, AG_GEO_S1N);
	ke = frame->ke1 + (int32_t)ag_fixedpoint_mul_s32_round(frame->ke2, mid, AG_GEO_S2E);
	ke = frame->ke0 + (int32_t)ag_fixedpoint_mul_s32_round(ke, mid, AG_GEO_S1E);

	dlat = to_lat - from_lat;
	dlon = to_lon - from_lon;
	north = (int32_t)ag_fixedpoint_mul_s32_round(dlat, kn, AG_GEO_S0);
	east = (int32_t)ag_fixedpoint_mul_s32_round(dlon, ke, AG_GEO_S0);

	/* Curvature of the path between the two points (Gauss mid-latitude formulas):
	 *   north (1 - dlon^2 (2 + sin^2 phi) / 24)
	 *   east  (1 + dlat^2 / 24 - dlon^2 sin^2 phi / 24)
	 * The corrections are relative, with AG_GEO_CORR fractional bits. */
	dlat_squared = (int32_t)(ag_fixedpoint_mul_s32(dlat, dlat) >> AG_GEO_QD);
	dlon_squared = (int32_t)(ag_fixedpoint_mul_s32(dlon, dlon) >> AG_GEO_QD);
	corr_north = (int32_t)ag_fixedpoint_mul_s32_round(dlon_squared, frame->cn, AG_GEO_SC);
	corr_east = (int32_t)(ag_fixedpoint_mul_s32_round(dlat_squared, AG_GEO_CD, AG_GEO_SC) -
						  ag_fixedpoint_mul_s32_round(dlon_squared, frame->ce, AG_GEO_SC));

	delta->north = north - (ag_geo_len_t)ag_fixedpoint_mul_s32_round(north, corr_north, AG_GEO_CORR);
	delta->east = east + (ag_geo_len_t)ag_fixedpoint_mul_s32_round(east, corr_east, AG_GEO_CORR);
	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_frame_project(const ag_geo_frame_t* frame, const ag_geo_point_t* point,
										   ag_geo_vec_t* local) {
	ag_geo_coord_result_t result;
	int32_t dlat;
	int32_t dlon;
	int32_t kn;
	int32_t ke;
	int32_t dlon_squared;

	if ((frame == NULL) || (point == NULL) || (local == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	result = frame_offset(frame, point, &dlat, &dlon);
	if (result != AG_GEO_COORD_SUCCESS) {
		return result;
	}

	/* Second-order expansion of the tangent plane at the origin:
	 *   east  = (ke0 + ke1 dlat) dlon
	 *   north = (kn0 + kn1 dlat / 2) dlat + kq dlon^2 */
	kn = frame->kn0 + (int32_t)ag_fixedpoint_mul_s32_round(frame->kn1, dlat, AG_GEO_S1N + 1);
	ke = frame->ke0 + (int32_t)ag_fixedpoint_mul_s32_round(frame->ke1, dlat, AG_GEO_S1E);
	dlon_squared = (int32_t)(ag_fixedpoint_mul_s32(dlon, dlon) >> AG_GEO_QSH);

	local->east = (ag_geo_len_t)ag_fixedpoint_mul_s32_round(dlon, ke, AG_GEO_S0);
	local->north = (ag_geo_len_t)(ag_fixedpoint_mul_s32_round(dlat, kn, AG_GEO_S0) +
								  ag_fixedpoint_mul_s32_round(frame->kq, dlon_squared, AG_GEO_SQ));
	return AG_GEO_COORD_SUCCESS;
}

/*============================================================================*/
/* DISTANCE AND BEARING                                                       */
/*============================================================================*/

ag_geo_coord_result_t ag_geo_distance_squared(const ag_geo_frame_t* frame, const ag_geo_point_t* a,
											  const ag_geo_point_t* b, uint64_t* distance_squared) {
	ag_geo_vec_t delta;
	ag_geo_coord_result_t result;

	if (distance_squared == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	result = ag_geo_frame_delta(frame, a, b, &delta);
	if (result == AG_GEO_COORD_SUCCESS) {
		*distance_squared = (uint64_t)ag_fixedpoint_mul_s32(delta.east, delta.east) +
							(uint64_t)ag_fixedpoint_mul_s32(delta.north, delta.north);
	}
	return result;
}

ag_geo_coord_result_t ag_geo_distance(const ag_geo_frame_t* frame, const ag_geo_point_t* a, const ag_geo_point_t* b,
									  ag_geo_len_t* distance) {
	uint64_t squared;
	ag_geo_coord_result_t result;

	if (distance == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	result = ag_geo_distance_squared(frame, a, b, &squared);
	if (result == AG_GEO_COORD_SUCCESS) {
		*distance = (ag_geo_len_t)ag_fixedpoint_sqrt_u64(squared);
	}
	return result;
}

ag_geo_coord_result_t ag_geo_bearing(const ag_geo_frame_t* frame, const ag_geo_point_t* from, const ag_geo_point_t* to,
									 int32_t* bearing) {
	ag_geo_vec_t delta;
	ag_geo_coord_result_t result;
	uint32_t units;

	if (bearing == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	result = ag_geo_frame_delta(frame, from, to, &delta);
	if (result != AG_GEO_COORD_SUCCESS) {
		return result;
	}
	if ((delta.east == 0) && (delta.north == 0)) {
		return AG_GEO_COORD_ERROR_DEGENERATE;
	}

	/* Clockwise from North: the angle of the vector with North as the x axis */
	units = (uint32_t)((ag_fixedpoint_mul_u32(ag_fixedpoint_atan2(delta.east, delta.north), BEARING_TURN) +
						UINT64_C(0x80000000)) >>
					   32);
	*bearing = (int32_t)((units >= BEARING_TURN) ? 0U : units);
	return AG_GEO_COORD_SUCCESS;
}

/*============================================================================*/
/* TRAVELLED DISTANCE                                                         */
/*============================================================================*/

ag_geo_coord_result_t ag_geo_path_init(ag_geo_path_t* path) {
	if (path == NULL) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	(void)ag_geo_point_init(&path->last);
	path->length = 0;
	path->has_last = false;
	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_path_add(ag_geo_path_t* path, const ag_geo_frame_t* frame, const ag_geo_point_t* point) {
	ag_geo_len_t step = 0;
	ag_geo_coord_result_t result;

	if ((path == NULL) || (frame == NULL) || (point == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	/* The first position is measured against itself, which only checks it */
	result = ag_geo_distance(frame, path->has_last ? &path->last : point, point, &step);
	if (result == AG_GEO_COORD_SUCCESS) {
		path->length += (uint64_t)step;
		path->last = *point;
		path->has_last = true;
	}
	return result;
}

uint64_t ag_geo_path_length_mm(const ag_geo_path_t* path) {
	if (path == NULL) {
		return 0;
	}
	return (path->length + (AG_GEO_COORD_LEN_PER_MM / 2U)) / AG_GEO_COORD_LEN_PER_MM;
}
