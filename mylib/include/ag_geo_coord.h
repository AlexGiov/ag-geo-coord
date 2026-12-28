/**
 * @file ag_geo_coord.h
 * @brief Geographic coordinates on the WGS84 ellipsoid, in integer arithmetic
 *
 * Data types and calculations for GNSS positions on a local scale (a race
 * track, a few kilometres): distance, bearing, local East/North coordinates,
 * timing lines with interpolated crossing instant, areas, travelled distance
 * and conversion from receiver formats.
 *
 * The library uses no floating point. Latitude and longitude are integers at
 * the resolution of the receiver; every calculation starts from an integer
 * difference of coordinates and is carried out in fixed-point by the
 * ag_fixedpoint library, so results are identical on every platform.
 *
 * @par Coordinate system
 * - Datum: WGS84 (EPSG:4326)
 * - Latitude: positive North, [-90, +90] degrees
 * - Longitude: positive East, [-180, +180] degrees
 * - Altitude: millimetres above the WGS84 ellipsoid
 *
 * @par Units
 * - Angles: ::ag_geo_deg_t, units of 1e-7 or 1e-9 degrees (AG_GEO_COORD_RESOLUTION)
 * - Lengths: ::ag_geo_len_t, sixteenths of a millimetre
 * - Bearings: units of 1e-5 degrees, clockwise from North
 *
 * @copyright Copyright (c) 2026, Race1Up Project.
 * All rights reserved.
 *
 * @par License:
 * This software is proprietary and confidential.
 */

#ifndef AG_GEO_COORD_H
#define AG_GEO_COORD_H

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================*/
/* INCLUDES                                                                   */
/*============================================================================*/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ag_geo_coord_config.h"

#ifndef AG_GEO_COORD_RESOLUTION
#define AG_GEO_COORD_RESOLUTION 7
#endif

/*============================================================================*/
/* ANGLES                                                                     */
/*============================================================================*/

/**
 * @typedef ag_geo_deg_t
 * @brief Latitude or longitude, in units of 10^-AG_GEO_COORD_RESOLUTION degrees
 *
 * @def AG_GEO_COORD_UNITS_PER_DEG
 * @brief Number of ::ag_geo_deg_t units in one degree
 *
 * @def AG_GEO_COORD_DEG_E7
 * @brief Convert a value in 1e-7 degrees to ::ag_geo_deg_t, at any resolution
 *
 * @def AG_GEO_COORD_DEG_INVALID
 * @brief Marker for a coordinate that has not been set
 */
#if AG_GEO_COORD_RESOLUTION == 7
typedef int32_t ag_geo_deg_t;
#define AG_GEO_COORD_UNITS_PER_DEG INT32_C(10000000)
#define AG_GEO_COORD_DEG_E7(e7) ((ag_geo_deg_t)(e7))
#define AG_GEO_COORD_DEG_INVALID INT32_MAX
#elif AG_GEO_COORD_RESOLUTION == 9
typedef int64_t ag_geo_deg_t;
#define AG_GEO_COORD_UNITS_PER_DEG INT64_C(1000000000)
#define AG_GEO_COORD_DEG_E7(e7) ((ag_geo_deg_t)(e7) * 100)
#define AG_GEO_COORD_DEG_INVALID INT64_MAX
#else
#error "AG_GEO_COORD_RESOLUTION must be 7 or 9"
#endif

/** Largest valid latitude (North Pole) */
#define AG_GEO_COORD_LAT_MAX (90 * AG_GEO_COORD_UNITS_PER_DEG)

/** Largest valid longitude (antimeridian) */
#define AG_GEO_COORD_LON_MAX (180 * AG_GEO_COORD_UNITS_PER_DEG)

/*============================================================================*/
/* LENGTHS AND BEARINGS                                                       */
/*============================================================================*/

/**
 * @brief Length in sixteenths of a millimetre
 *
 * The range is about +/-134 km. Use ag_geo_len_to_mm() and
 * ag_geo_len_from_mm() to convert.
 */
typedef int32_t ag_geo_len_t;

/** Number of ::ag_geo_len_t units in one millimetre */
#define AG_GEO_COORD_LEN_PER_MM 16

/** Number of bearing units in one degree */
#define AG_GEO_COORD_BEARING_PER_DEG 100000

/**
 * @brief Convert millimetres to ::ag_geo_len_t
 * @param[in] mm Length in millimetres, within +/-134 000 000
 * @return Length in sixteenths of a millimetre
 */
static inline ag_geo_len_t ag_geo_len_from_mm(int32_t mm) { return mm * AG_GEO_COORD_LEN_PER_MM; }

/**
 * @brief Convert ::ag_geo_len_t to millimetres, rounded to the nearest
 * @param[in] len Length in sixteenths of a millimetre
 * @return Length in millimetres
 */
static inline int32_t ag_geo_len_to_mm(ag_geo_len_t len) {
	const int32_t whole = len / AG_GEO_COORD_LEN_PER_MM;
	const int32_t rest = len % AG_GEO_COORD_LEN_PER_MM; /* has the sign of len */

	if (rest >= (AG_GEO_COORD_LEN_PER_MM / 2)) {
		return whole + 1;
	}
	if (rest <= -(AG_GEO_COORD_LEN_PER_MM / 2)) {
		return whole - 1;
	}
	return whole;
}

/*============================================================================*/
/* VALIDITY LIMITS                                                            */
/*============================================================================*/

/**
 * @brief Half-width of a local frame, in latitude and in longitude (0.4 degrees)
 *
 * Points used with a frame must lie within this offset from its origin: about
 * 44 km north-south, and 44 km times the cosine of the latitude east-west.
 */
#define AG_GEO_COORD_FRAME_RANGE ((AG_GEO_COORD_UNITS_PER_DEG / 10) * 4)

/** Largest latitude, North or South, of the origin of a local frame (85 degrees) */
#define AG_GEO_COORD_FRAME_LAT_MAX (85 * AG_GEO_COORD_UNITS_PER_DEG)

/** Lowest altitude of the origin of a local frame (-10 km) */
#define AG_GEO_COORD_FRAME_ALT_MIN_MM (-10000000)

/** Highest altitude of the origin of a local frame (100 km) */
#define AG_GEO_COORD_FRAME_ALT_MAX_MM (100000000)

/**
 * @brief Largest offset, in latitude and in longitude, in line and polygon tests (1 degree)
 *
 * The two ends of a line, and every point tested against a line or a polygon,
 * must lie within this offset from each other.
 */
#define AG_GEO_COORD_LINE_RANGE AG_GEO_COORD_UNITS_PER_DEG

/*============================================================================*/
/* TYPE DEFINITIONS                                                           */
/*============================================================================*/

/**
 * @brief Result codes
 */
typedef enum {
	AG_GEO_COORD_SUCCESS = 0,		   ///< Operation completed
	AG_GEO_COORD_ERROR_INVALID_PARAM,  ///< NULL pointer or malformed argument
	AG_GEO_COORD_ERROR_OUT_OF_RANGE,   ///< Value outside the range supported by the operation
	AG_GEO_COORD_ERROR_INVALID_COORD,  ///< Latitude or longitude outside WGS84 limits, or not set
	AG_GEO_COORD_ERROR_DEGENERATE	   ///< Coincident points: the result is not defined
} ag_geo_coord_result_t;

/**
 * @brief Geographic point
 *
 * @note The altitude is the height above the WGS84 ellipsoid (the `height`
 *       field of u-blox receivers), not above mean sea level. Use 0 if unknown.
 */
typedef struct {
	ag_geo_deg_t lat;  ///< Latitude, positive North
	ag_geo_deg_t lon;  ///< Longitude, positive East
	int32_t alt_mm;	   ///< Height above the ellipsoid, in millimetres
} ag_geo_point_t;

/**
 * @brief Horizontal vector, or position in a local frame
 */
typedef struct {
	ag_geo_len_t east;	 ///< Component towards East
	ag_geo_len_t north;	 ///< Component towards North
} ag_geo_vec_t;

/**
 * @brief Local frame: an origin and the scale factors of the ellipsoid around it
 *
 * Filled by ag_geo_frame_init(), which is the only function that needs
 * trigonometry. The structure holds plain data: it can be copied, stored and
 * reloaded, as long as the library version and AG_GEO_COORD_RESOLUTION do not change.
 * The scale fields are internal and must not be modified.
 */
typedef struct {
	ag_geo_point_t origin;	///< Origin of the frame
	int32_t kn0;			///< North scale at the origin
	int32_t kn1;			///< Change of the North scale with latitude
	int32_t ke0;			///< East scale at the origin
	int32_t ke1;			///< Change of the East scale with latitude, first order
	int32_t ke2;			///< Change of the East scale with latitude, second order
	int32_t kq;				///< Northward bend of a parallel
	int32_t cn;				///< Curvature correction of the North component of a path
	int32_t ce;				///< Curvature correction of the East component of a path
} ag_geo_frame_t;

/**
 * @brief Line between two points: a finish line, a sector boundary, a timing gate
 */
typedef struct {
	ag_geo_point_t a;  ///< First end
	ag_geo_point_t b;  ///< Second end
} ag_geo_line_t;

/**
 * @brief Side of a line, for an observer going from its first end to its second end
 */
typedef enum {
	AG_GEO_SIDE_ON = 0,	 ///< On the line or on its extension
	AG_GEO_SIDE_LEFT,	 ///< To the left
	AG_GEO_SIDE_RIGHT	 ///< To the right
} ag_geo_side_t;

/**
 * @brief Direction of a crossing, for an observer going from the first end of the line to the second
 */
typedef enum {
	AG_GEO_CROSSING_NONE = 0,		///< The line was not crossed
	AG_GEO_CROSSING_LEFT_TO_RIGHT,	///< Crossed from the left side to the right side
	AG_GEO_CROSSING_RIGHT_TO_LEFT	///< Crossed from the right side to the left side
} ag_geo_crossing_dir_t;

/**
 * @brief Result of a line crossing test between two consecutive positions
 */
typedef struct {
	ag_geo_crossing_dir_t direction;  ///< Whether and how the line was crossed
	uint32_t fraction;				  ///< Position of the crossing between the two fixes, in units of 2^-32
} ag_geo_crossing_t;

/**
 * @brief Rectangle in latitude and longitude, given by two opposite corners
 */
typedef struct {
	ag_geo_point_t corner_a;  ///< First corner
	ag_geo_point_t corner_c;  ///< Opposite corner
} ag_geo_rect_t;

/**
 * @brief Accumulator of the distance travelled along a sequence of positions
 */
typedef struct {
	ag_geo_point_t last;  ///< Last position added
	uint64_t length;	  ///< Distance so far, in sixteenths of a millimetre
	bool has_last;		  ///< True once the first position has been added
} ag_geo_path_t;

/*============================================================================*/
/* POINTS                                                                     */
/*============================================================================*/

/**
 * @brief Mark a point as not set
 * @param[out] point Point to initialise
 * @return AG_GEO_COORD_SUCCESS, or AG_GEO_COORD_ERROR_INVALID_PARAM if point is NULL
 */
ag_geo_coord_result_t ag_geo_point_init(ag_geo_point_t* point);

/**
 * @brief Set a point, checking the coordinates
 * @param[out] point Point to set; unchanged on error
 * @param[in] lat Latitude, within +/-AG_GEO_COORD_LAT_MAX
 * @param[in] lon Longitude, within +/-AG_GEO_COORD_LON_MAX
 * @param[in] alt_mm Height above the ellipsoid in millimetres, 0 if unknown
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM or AG_GEO_COORD_ERROR_INVALID_COORD
 */
ag_geo_coord_result_t ag_geo_point_set(ag_geo_point_t* point, ag_geo_deg_t lat, ag_geo_deg_t lon, int32_t alt_mm);

/**
 * @brief Check that latitude and longitude are within WGS84 limits
 * @param[in] point Point to check
 * @return true if valid; false if out of limits, not set or NULL
 */
bool ag_geo_point_is_valid(const ag_geo_point_t* point);

/**
 * @brief Describe a result code
 * @param[in] result Result code
 * @return Constant string, never NULL
 */
const char* ag_geo_coord_get_error_string(ag_geo_coord_result_t result);

/*============================================================================*/
/* LOCAL FRAME, DISTANCE AND BEARING                                          */
/*============================================================================*/

/**
 * @brief Prepare a local frame around an origin
 *
 * Computes the WGS84 radii of curvature at the origin, at its height, and
 * their variation with latitude. Call it once per track; distances are then
 * computed with a few multiplications.
 *
 * @param[out] frame Frame to fill; unchanged on error
 * @param[in] origin Origin, with latitude within +/-AG_GEO_COORD_FRAME_LAT_MAX and
 *            altitude between AG_GEO_COORD_FRAME_ALT_MIN_MM and AG_GEO_COORD_FRAME_ALT_MAX_MM
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM,
 *         AG_GEO_COORD_ERROR_INVALID_COORD or AG_GEO_COORD_ERROR_OUT_OF_RANGE
 *
 * @note Lengths are horizontal and refer to the height of the origin: a height
 *       difference of 1 m changes them by 0.16 mm per kilometre. Choose an
 *       origin at the typical altitude of the track.
 */
ag_geo_coord_result_t ag_geo_frame_init(ag_geo_frame_t* frame, const ag_geo_point_t* origin);

/**
 * @brief East and North components of the path from one point to another
 *
 * Uses the scale factors at the mean latitude of the two points and corrects
 * for the curvature of the path. For points within 2.5 km of the origin the
 * length of the result is within 0.1 mm of the geodesic, at any latitude; for
 * points within 20 km it is within 1.5 mm.
 *
 * @param[in] frame Local frame
 * @param[in] from Start point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[in] to End point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[out] delta Components of the path
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM,
 *         AG_GEO_COORD_ERROR_INVALID_COORD or AG_GEO_COORD_ERROR_OUT_OF_RANGE
 */
ag_geo_coord_result_t ag_geo_frame_delta(const ag_geo_frame_t* frame, const ag_geo_point_t* from,
										 const ag_geo_point_t* to, ag_geo_vec_t* delta);

/**
 * @brief Position of a point on a plane centred on the origin of the frame
 *
 * Maps every point of an area to the same plane, so that plain Euclidean
 * geometry applies between them (for example to draw a track map). Within
 * 2.5 km of the origin, distances on the plane are within 1 mm of the geodesic
 * up to 60 degrees of latitude; the error grows towards the poles, to 15 mm at
 * 85 degrees.
 *
 * @param[in] frame Local frame
 * @param[in] point Point to project, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[out] local Position relative to the origin
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM,
 *         AG_GEO_COORD_ERROR_INVALID_COORD or AG_GEO_COORD_ERROR_OUT_OF_RANGE
 *
 * @note For the distance between two points ag_geo_distance() is more accurate.
 */
ag_geo_coord_result_t ag_geo_frame_project(const ag_geo_frame_t* frame, const ag_geo_point_t* point,
										   ag_geo_vec_t* local);

/**
 * @brief Horizontal distance between two points
 * @param[in] frame Local frame
 * @param[in] a First point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[in] b Second point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[out] distance Distance, never negative
 * @return As ag_geo_frame_delta()
 */
ag_geo_coord_result_t ag_geo_distance(const ag_geo_frame_t* frame, const ag_geo_point_t* a, const ag_geo_point_t* b,
									  ag_geo_len_t* distance);

/**
 * @brief Square of the horizontal distance between two points
 *
 * Avoids the square root: use it to compare distances with each other or with
 * a threshold.
 *
 * @param[in] frame Local frame
 * @param[in] a First point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[in] b Second point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[out] distance_squared Square of the distance, in units of (1/16 mm)^2
 * @return As ag_geo_frame_delta()
 */
ag_geo_coord_result_t ag_geo_distance_squared(const ag_geo_frame_t* frame, const ag_geo_point_t* a,
											  const ag_geo_point_t* b, uint64_t* distance_squared);

/**
 * @brief Bearing of the path from one point to another, at its midpoint
 * @param[in] frame Local frame
 * @param[in] from Start point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[in] to End point, within AG_GEO_COORD_FRAME_RANGE of the origin
 * @param[out] bearing Bearing in units of 1e-5 degrees, clockwise from North, from 0 to 35 999 999
 * @return As ag_geo_frame_delta(), or AG_GEO_COORD_ERROR_DEGENERATE if the points coincide
 */
ag_geo_coord_result_t ag_geo_bearing(const ag_geo_frame_t* frame, const ag_geo_point_t* from, const ag_geo_point_t* to,
									 int32_t* bearing);

/*============================================================================*/
/* LINES                                                                      */
/*============================================================================*/

/**
 * @brief Mark a line as not set
 * @param[out] line Line to initialise
 * @return AG_GEO_COORD_SUCCESS, or AG_GEO_COORD_ERROR_INVALID_PARAM if line is NULL
 */
ag_geo_coord_result_t ag_geo_line_init(ag_geo_line_t* line);

/**
 * @brief Set a line from its two ends
 * @param[out] line Line to set; unchanged on error
 * @param[in] a First end
 * @param[in] b Second end, within AG_GEO_COORD_LINE_RANGE of the first
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM, AG_GEO_COORD_ERROR_INVALID_COORD,
 *         AG_GEO_COORD_ERROR_OUT_OF_RANGE, or AG_GEO_COORD_ERROR_DEGENERATE if the ends coincide
 */
ag_geo_coord_result_t ag_geo_line_set(ag_geo_line_t* line, const ag_geo_point_t* a, const ag_geo_point_t* b);

/**
 * @brief Check that a line can be used
 * @param[in] line Line to check
 * @return true if both ends are valid, distinct and within AG_GEO_COORD_LINE_RANGE of each other
 */
bool ag_geo_line_is_valid(const ag_geo_line_t* line);

/**
 * @brief Side of a line on which a point lies
 *
 * The test is exact: it uses integer products of coordinate differences, with
 * no rounding and no trigonometry.
 *
 * @param[in] line Line
 * @param[in] point Point, within AG_GEO_COORD_LINE_RANGE of the first end of the line
 * @param[out] side Side of the line, extended beyond its ends
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM, AG_GEO_COORD_ERROR_INVALID_COORD,
 *         AG_GEO_COORD_ERROR_OUT_OF_RANGE or AG_GEO_COORD_ERROR_DEGENERATE
 */
ag_geo_coord_result_t ag_geo_line_side(const ag_geo_line_t* line, const ag_geo_point_t* point, ag_geo_side_t* side);

/**
 * @brief Test whether the path between two consecutive positions crosses a line
 *
 * A crossing is reported when the path starts strictly on one side and ends on
 * the line or on the other side, and meets the line between its two ends (ends
 * included). A position exactly on the line therefore belongs to the path that
 * arrives there: a sequence of positions never reports the same crossing twice.
 *
 * @param[in] line Line
 * @param[in] from Earlier position, within AG_GEO_COORD_LINE_RANGE of the first end of the line
 * @param[in] to Later position, within AG_GEO_COORD_LINE_RANGE of the first end of the line
 * @param[out] crossing Direction of the crossing and its position between the two fixes
 * @return AG_GEO_COORD_SUCCESS (also when there is no crossing), AG_GEO_COORD_ERROR_INVALID_PARAM,
 *         AG_GEO_COORD_ERROR_INVALID_COORD, AG_GEO_COORD_ERROR_OUT_OF_RANGE or AG_GEO_COORD_ERROR_DEGENERATE
 *
 * @note Whether the line is crossed is decided exactly. The position of the
 *       crossing treats line and path as straight in latitude and longitude:
 *       for a line of 30 m and a step of 12 m it is within 0.003 % of the step
 *       (0.4 mm) up to 60 degrees of latitude.
 */
ag_geo_coord_result_t ag_geo_line_crossing(const ag_geo_line_t* line, const ag_geo_point_t* from,
										   const ag_geo_point_t* to, ag_geo_crossing_t* crossing);

/**
 * @brief Time elapsed from the earlier fix to the crossing
 *
 * Assumes constant velocity between the two fixes.
 *
 * @param[in] crossing Result of ag_geo_line_crossing()
 * @param[in] interval Time between the two fixes, in any unit
 * @return Time from the earlier fix to the crossing, in the same unit, rounded
 *         to the nearest; 0 if crossing is NULL or reports no crossing
 */
uint32_t ag_geo_crossing_offset(const ag_geo_crossing_t* crossing, uint32_t interval);

/*============================================================================*/
/* AREAS                                                                      */
/*============================================================================*/

/**
 * @brief Mark a rectangle as not set
 * @param[out] rect Rectangle to initialise
 * @return AG_GEO_COORD_SUCCESS, or AG_GEO_COORD_ERROR_INVALID_PARAM if rect is NULL
 */
ag_geo_coord_result_t ag_geo_rect_init(ag_geo_rect_t* rect);

/**
 * @brief Set a rectangle from two opposite corners
 *
 * The rectangle spans the latitudes between the two corners and the shorter
 * arc of longitude between them, so it may straddle the antimeridian.
 *
 * @param[out] rect Rectangle to set; unchanged on error
 * @param[in] corner_a First corner
 * @param[in] corner_c Opposite corner
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM or AG_GEO_COORD_ERROR_INVALID_COORD
 */
ag_geo_coord_result_t ag_geo_rect_set(ag_geo_rect_t* rect, const ag_geo_point_t* corner_a,
									  const ag_geo_point_t* corner_c);

/**
 * @brief Check that both corners of a rectangle are valid
 * @param[in] rect Rectangle to check
 * @return true if valid; false if not, or if rect is NULL
 */
bool ag_geo_rect_is_valid(const ag_geo_rect_t* rect);

/**
 * @brief Test whether a point lies in a rectangle, border included
 * @param[in] rect Rectangle
 * @param[in] point Point to test
 * @param[out] inside true if the point is in the rectangle
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM or AG_GEO_COORD_ERROR_INVALID_COORD
 */
ag_geo_coord_result_t ag_geo_rect_contains(const ag_geo_rect_t* rect, const ag_geo_point_t* point, bool* inside);

/**
 * @brief Test whether a point lies in a polygon, border included
 *
 * The polygon is closed automatically from the last vertex to the first, may be
 * convex or concave, and may be listed in either direction. The test is exact.
 *
 * @param[in] vertices Vertices of the polygon
 * @param[in] count Number of vertices, at least 3
 * @param[in] point Point to test, within AG_GEO_COORD_LINE_RANGE of every vertex
 * @param[out] inside true if the point is in the polygon
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM, AG_GEO_COORD_ERROR_INVALID_COORD
 *         or AG_GEO_COORD_ERROR_OUT_OF_RANGE
 */
ag_geo_coord_result_t ag_geo_polygon_contains(const ag_geo_point_t* vertices, size_t count, const ag_geo_point_t* point,
											  bool* inside);

/*============================================================================*/
/* TRAVELLED DISTANCE                                                         */
/*============================================================================*/

/**
 * @brief Start a new path with no positions
 * @param[out] path Path to initialise
 * @return AG_GEO_COORD_SUCCESS, or AG_GEO_COORD_ERROR_INVALID_PARAM if path is NULL
 */
ag_geo_coord_result_t ag_geo_path_init(ag_geo_path_t* path);

/**
 * @brief Add a position to a path
 *
 * Adds the horizontal distance from the previous position. Receiver noise adds
 * up too: a stationary receiver still accumulates distance, so the application
 * should skip positions while the vehicle is not moving.
 *
 * @param[in,out] path Path; unchanged on error
 * @param[in] frame Local frame
 * @param[in] point New position, within AG_GEO_COORD_FRAME_RANGE of the origin of the frame
 * @return As ag_geo_frame_delta()
 */
ag_geo_coord_result_t ag_geo_path_add(ag_geo_path_t* path, const ag_geo_frame_t* frame, const ag_geo_point_t* point);

/**
 * @brief Distance travelled along a path
 * @param[in] path Path
 * @return Distance in millimetres, rounded to the nearest; 0 if path is NULL
 */
uint64_t ag_geo_path_length_mm(const ag_geo_path_t* path);

/*============================================================================*/
/* RECEIVER FORMATS                                                           */
/*============================================================================*/

/**
 * @brief Set a point from the fields of a u-blox UBX-NAV-PVT message
 * @param[out] point Point to set; unchanged on error
 * @param[in] lat Field `lat`, in 1e-7 degrees
 * @param[in] lon Field `lon`, in 1e-7 degrees
 * @param[in] height_mm Field `height` (above the ellipsoid, not `hMSL`), in millimetres
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM or AG_GEO_COORD_ERROR_INVALID_COORD
 */
ag_geo_coord_result_t ag_geo_point_from_ubx_pvt(ag_geo_point_t* point, int32_t lat, int32_t lon, int32_t height_mm);

/**
 * @brief Set a point from the fields of a u-blox UBX-NAV-HPPOSLLH message
 *
 * With AG_GEO_COORD_RESOLUTION 9 the position is stored without loss. With 7
 * the high-precision parts are rounded into the 1e-7 degree value.
 *
 * @param[out] point Point to set; unchanged on error
 * @param[in] lat Field `lat`, in 1e-7 degrees
 * @param[in] lon Field `lon`, in 1e-7 degrees
 * @param[in] lat_hp Field `latHp`, in 1e-9 degrees, from -99 to +99
 * @param[in] lon_hp Field `lonHp`, in 1e-9 degrees, from -99 to +99
 * @param[in] height_mm Field `height` (above the ellipsoid), in millimetres
 * @param[in] height_hp Field `heightHp`, in 0.1 mm, from -9 to +9
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM, AG_GEO_COORD_ERROR_INVALID_COORD,
 *         or AG_GEO_COORD_ERROR_OUT_OF_RANGE if a high-precision part is outside its range
 */
ag_geo_coord_result_t ag_geo_point_from_ubx_hpposllh(ag_geo_point_t* point, int32_t lat, int32_t lon, int8_t lat_hp,
													 int8_t lon_hp, int32_t height_mm, int8_t height_hp);

/**
 * @brief Split a point into the latitude and longitude fields of UBX messages
 *
 * @param[in] point Point to convert
 * @param[out] lat Latitude in 1e-7 degrees
 * @param[out] lon Longitude in 1e-7 degrees
 * @param[out] lat_hp High-precision part of the latitude in 1e-9 degrees; may be NULL
 * @param[out] lon_hp High-precision part of the longitude in 1e-9 degrees; may be NULL
 * @return AG_GEO_COORD_SUCCESS, AG_GEO_COORD_ERROR_INVALID_PARAM or AG_GEO_COORD_ERROR_INVALID_COORD
 *
 * @note When a high-precision output is NULL, the 1e-7 degree value is rounded
 *       to the nearest; otherwise the two parts add up to the exact value.
 */
ag_geo_coord_result_t ag_geo_point_to_ubx(const ag_geo_point_t* point, int32_t* lat, int32_t* lon, int8_t* lat_hp,
										  int8_t* lon_hp);

/**
 * @brief Convert an NMEA 0183 coordinate field
 *
 * Reads a latitude (`ddmm.mmmm`) or a longitude (`dddmm.mmmm`) with any number
 * of decimals of minutes, of which the first 9 are used. The field may end
 * with a string terminator, a comma or an asterisk, so it can be read in place
 * inside a sentence.
 *
 * @param[in] field Coordinate field, for example "4537.2033"
 * @param[in] hemisphere 'N' or 'S' for a latitude, 'E' or 'W' for a longitude
 * @param[out] value Coordinate, rounded to the nearest unit
 * @return AG_GEO_COORD_SUCCESS; AG_GEO_COORD_ERROR_INVALID_PARAM for a NULL
 *         pointer or a malformed field; AG_GEO_COORD_ERROR_INVALID_COORD for a
 *         value outside WGS84 limits
 */
ag_geo_coord_result_t ag_geo_deg_from_nmea(const char* field, char hemisphere, ag_geo_deg_t* value);

/** Size of the buffer needed by ag_geo_deg_to_nmea(), terminator included */
#define AG_GEO_COORD_NMEA_FIELD_SIZE 14

/**
 * @brief Format a coordinate as an NMEA 0183 field with 7 decimals of minutes
 *
 * The value is rounded to 1e-7 minutes (about 0.19 mm), which is exact for
 * multiples of 1e-7 degrees.
 *
 * @param[in] value Coordinate
 * @param[in] is_longitude false for a latitude (`ddmm.mmmmmmm`), true for a longitude (`dddmm.mmmmmmm`)
 * @param[out] field Buffer for the field, terminated
 * @param[in] size Size of the buffer, at least AG_GEO_COORD_NMEA_FIELD_SIZE
 * @param[out] hemisphere 'N', 'S', 'E' or 'W'
 * @return AG_GEO_COORD_SUCCESS; AG_GEO_COORD_ERROR_INVALID_PARAM for a NULL
 *         pointer or a buffer too small; AG_GEO_COORD_ERROR_INVALID_COORD for a
 *         value outside WGS84 limits
 */
ag_geo_coord_result_t ag_geo_deg_to_nmea(ag_geo_deg_t value, bool is_longitude, char* field, size_t size,
										 char* hemisphere);

#ifdef __cplusplus
}
#endif

#endif /* AG_GEO_COORD_H */
