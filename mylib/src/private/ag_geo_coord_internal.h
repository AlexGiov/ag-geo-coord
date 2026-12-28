/**
 * @file ag_geo_coord_internal.h
 * @brief Private constants and helpers of the ag_geo_coord library
 *
 * Not part of the public API: applications must not include this file.
 */

#ifndef AG_GEO_COORD_INTERNAL_H
#define AG_GEO_COORD_INTERNAL_H

#include "ag_fixedpoint.h"
#include "ag_geo_coord.h"

/*============================================================================*/
/* WGS84 IN FIXED-POINT                                                       */
/*============================================================================*/

/*
 * Symbols used below:
 *   a   semi-major axis of WGS84, 6 378 137 m
 *   e2  first eccentricity squared, f(2 - f) with 1/f = 298.257223563
 *   u   one unit of ag_geo_deg_t in radians: pi / 180 / 10^AG_GEO_COORD_RESOLUTION
 *   L   output units per metre: 16 000 (sixteenths of a millimetre)
 *
 * A scale factor converts a difference of latitude or longitude, in
 * ag_geo_deg_t units, to a length in ag_geo_len_t units. It is stored in an
 * int32_t with AG_GEO_S0 fractional bits; the factors that describe how it
 * changes with latitude carry the additional fractional bits listed here.
 * Every constant is checked against its formula in the unit tests.
 */

/** e2 with 38 fractional bits */
#define AG_GEO_E2_Q38 INT32_C(1840137160)

/** 2^64 / (360 * 10^7): turns of 2^-64 in one unit of 1e-7 degrees */
#define AG_GEO_TURN64_PER_E7 INT64_C(5124095576)

/** 2^64 / (360 * 10^9): turns of 2^-64 in one unit of 1e-9 degrees */
#define AG_GEO_TURN64_PER_E9 INT64_C(51240956)

#if AG_GEO_COORD_RESOLUTION == 7

#define AG_GEO_S0 23  /**< Fractional bits of a scale factor */
#define AG_GEO_S1N 36 /**< Additional fractional bits of kn1 */
#define AG_GEO_S1E 29 /**< Additional fractional bits of ke1 */
#define AG_GEO_S2E 30 /**< Additional fractional bits of ke2, beyond those of ke1 */
#define AG_GEO_SQ 41  /**< Fractional bits of kq */
#define AG_GEO_QSH 13 /**< Bits dropped from the squared longitude offset of a point from the origin */
#define AG_GEO_QD 15  /**< Bits dropped from a squared difference between two points */
#define AG_GEO_SC 36  /**< Additional fractional bits of the curvature factors */

#define AG_GEO_CM INT32_C(1484102808)	  /**< a (1 - e2) u L 2^S0 */
#define AG_GEO_CN INT32_C(1494104914)	  /**< a u L 2^S0 */
#define AG_GEO_CM1H INT32_C(1787404379)	  /**< 3/2 a (1 - e2) e2 u^2 L 2^(S0 + S1N) */
#define AG_GEO_CME INT32_C(1390628829)	  /**< a (1 - e2) u^2 L 2^(S0 + S1E) */
#define AG_GEO_CK2 INT32_C(1303042168)	  /**< 1/2 a (1 - e2) u^3 L 2^(S0 + S1E + S2E) */
#define AG_GEO_CQ INT32_C(1400000968)	  /**< 1/4 a u^2 L 2^(QSH + SQ) */
#define AG_GEO_CH_Q32 INT32_C(1006113814) /**< u L / 1000 2^S0 2^32: scale factor per millimetre of height */
#define AG_GEO_CHE_Q32 INT32_C(942745252) /**< u^2 L / 1000 2^(S0 + S1E) 2^32: ke1 per millimetre of height */
#define AG_GEO_CD INT32_C(314248417)	  /**< u^2 / 24 2^(QD + CORR + SC) */

#else /* AG_GEO_COORD_RESOLUTION == 9 */

#define AG_GEO_S0 30
#define AG_GEO_S1N 42
#define AG_GEO_S1E 35
#define AG_GEO_S2E 37
#define AG_GEO_SQ 40
#define AG_GEO_QSH 27
#define AG_GEO_QD 29
#define AG_GEO_SC 36

#define AG_GEO_CM INT32_C(1899651594)
#define AG_GEO_CN INT32_C(1912454289)
#define AG_GEO_CM1H INT32_C(1464241667)
#define AG_GEO_CME INT32_C(1139203137)
#define AG_GEO_CK2 INT32_C(1366338745)
#define AG_GEO_CQ INT32_C(1146880793)
#define AG_GEO_CH_Q32 INT32_C(1287825681)
#define AG_GEO_CHE_Q32 INT32_C(772296910)
#define AG_GEO_CD INT32_C(514864607)

#endif

/** Fractional bits of the relative corrections applied to the components of a path */
#define AG_GEO_CORR 40

/*============================================================================*/
/* HELPERS                                                                    */
/*============================================================================*/

/** Full turn in ag_geo_deg_t units, as a 64-bit value */
#define AG_GEO_TURN (INT64_C(360) * AG_GEO_COORD_UNITS_PER_DEG)

/**
 * @brief Check that a point is not NULL and within WGS84 limits
 */
static inline bool ag_geo_valid(const ag_geo_point_t* point) {
	return (point != NULL) && (point->lat >= -AG_GEO_COORD_LAT_MAX) && (point->lat <= AG_GEO_COORD_LAT_MAX) &&
		   (point->lon >= -AG_GEO_COORD_LON_MAX) && (point->lon <= AG_GEO_COORD_LON_MAX);
}

/**
 * @brief Difference of two longitudes, the short way around
 * @return to - from, in [-180, +180) degrees
 */
static inline int64_t ag_geo_lon_diff(ag_geo_deg_t from, ag_geo_deg_t to) {
	int64_t diff = (int64_t)to - (int64_t)from;

	if (diff >= (AG_GEO_TURN / 2)) {
		diff -= AG_GEO_TURN;
	} else if (diff < -(AG_GEO_TURN / 2)) {
		diff += AG_GEO_TURN;
	}
	return diff;
}

/**
 * @brief Offset of a point from a reference, if it is within a limit
 *
 * @param[in] ref Reference point (valid)
 * @param[in] point Point (valid)
 * @param[in] limit Largest accepted offset in latitude and in longitude; it must fit in int32_t
 * @param[out] dlat Latitude of the point minus that of the reference
 * @param[out] dlon Longitude of the point minus that of the reference, the short way around
 * @return true if both offsets are within the limit
 */
static inline bool ag_geo_offset(const ag_geo_point_t* ref, const ag_geo_point_t* point, int64_t limit, int32_t* dlat,
								 int32_t* dlon) {
	const int64_t dy = (int64_t)point->lat - (int64_t)ref->lat;
	const int64_t dx = ag_geo_lon_diff(ref->lon, point->lon);

	if ((dy > limit) || (dy < -limit) || (dx > limit) || (dx < -limit)) {
		return false;
	}
	*dlat = (int32_t)dy;
	*dlon = (int32_t)dx;
	return true;
}

#endif /* AG_GEO_COORD_INTERNAL_H */
