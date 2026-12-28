/**
 * @file test_ag_geo_frame.c
 * @brief Unit tests for ag_geo_coord: local frame, distance, bearing, travelled distance
 *
 * Accuracy is checked against the reference cases of geo_reference_vectors.h,
 * which do not depend on the library (see test/tools/gen_reference_vectors.py).
 */

#include "ag_geo_coord_internal.h"
#include "test_helpers.h"

#define PI_L 3.14159265358979323846264338327950288L
#define WGS84_A 6378137.0L
#define WGS84_F (1.0L / 298.257223563L)
#define WGS84_E2 (WGS84_F * (2.0L - WGS84_F))
#define UNIT_RAD (PI_L / 180.0L / (long double)AG_GEO_COORD_UNITS_PER_DEG)
#define LEN_PER_M 16000.0L

static long double len_to_mm(long double len) { return len / (long double)AG_GEO_COORD_LEN_PER_MM; }

/*============================================================================*/
/* CONSTANTS AND SCALE FACTORS                                                */
/*============================================================================*/

/* The integer constants of the library are the rounded values of their formulas */
static void test_constants_match_their_formulas(void** state) {
	(void)state;

	const long double u = UNIT_RAD;
	const long double am = WGS84_A * (1.0L - WGS84_E2);
	const struct {
		long double formula;
		int32_t constant;
	} cases[] = {
		{WGS84_E2 * powl(2.0L, 38), AG_GEO_E2_Q38},
		{am * u * LEN_PER_M * powl(2.0L, AG_GEO_S0), AG_GEO_CM},
		{WGS84_A * u * LEN_PER_M * powl(2.0L, AG_GEO_S0), AG_GEO_CN},
		{1.5L * am * WGS84_E2 * u * u * LEN_PER_M * powl(2.0L, AG_GEO_S0 + AG_GEO_S1N), AG_GEO_CM1H},
		{am * u * u * LEN_PER_M * powl(2.0L, AG_GEO_S0 + AG_GEO_S1E), AG_GEO_CME},
		{0.5L * am * u * u * u * LEN_PER_M * powl(2.0L, AG_GEO_S0 + AG_GEO_S1E + AG_GEO_S2E), AG_GEO_CK2},
		{0.25L * WGS84_A * u * u * LEN_PER_M * powl(2.0L, AG_GEO_QSH + AG_GEO_SQ), AG_GEO_CQ},
		{u * LEN_PER_M / 1000.0L * powl(2.0L, AG_GEO_S0 + 32), AG_GEO_CH_Q32},
		{u * u * LEN_PER_M / 1000.0L * powl(2.0L, AG_GEO_S0 + AG_GEO_S1E + 32), AG_GEO_CHE_Q32},
		{u * u / 24.0L * powl(2.0L, AG_GEO_QD + AG_GEO_CORR + AG_GEO_SC), AG_GEO_CD},
	};

	for (size_t i = 0; i < ARRAY_COUNT(cases); i++) {
		assert_true(fabsl(cases[i].formula - (long double)cases[i].constant) <= 0.51L);
	}
	assert_true(fabsl(powl(2.0L, 64) / 3.6e9L - (long double)AG_GEO_TURN64_PER_E7) <= 0.51L);
	assert_true(fabsl(powl(2.0L, 64) / 3.6e11L - (long double)AG_GEO_TURN64_PER_E9) <= 0.51L);
}

/* The scale factors of a frame against the closed formulas of the ellipsoid */
static void test_frame_scale_factors(void** state) {
	(void)state;

	static const double latitudes[] = {0.0,	 0.001,	 12.5, 30.0, 45.0,	45.62, 60.0,
									   75.0, 84.999, 85.0, -0.5, -33.9, -85.0};
	static const int32_t heights[] = {0, 500000, 4000000, -400000};
	long double worst[6] = {0};

	for (size_t i = 0; i < ARRAY_COUNT(latitudes); i++) {
		for (size_t j = 0; j < ARRAY_COUNT(heights); j++) {
			/* At 1e-9 degrees, every other latitude is not a multiple of 1e-7 degrees */
			const ag_geo_deg_t fine = (ag_geo_deg_t)(((i % 2U) != 0U) ? (37 / E9_PER_UNIT) : 0);
			const ag_geo_deg_t coarse = (ag_geo_deg_t)llround(latitudes[i] * 1e7) * (ag_geo_deg_t)(100 / E9_PER_UNIT);
			const ag_geo_point_t origin = {(coarse > 0) ? (coarse - fine) : (coarse + fine), 0, heights[j]};
			const long double phi = (long double)origin.lat * UNIT_RAD;
			const long double h = (long double)heights[j] / 1000.0L;
			const long double s = sinl(phi);
			const long double c = cosl(phi);
			const long double w2 = 1.0L - WGS84_E2 * s * s;
			const long double m = WGS84_A * (1.0L - WGS84_E2) / (w2 * sqrtl(w2));
			const long double n = WGS84_A / sqrtl(w2);
			const long double dm = 3.0L * WGS84_A * (1.0L - WGS84_E2) * WGS84_E2 * s * c / (w2 * w2 * sqrtl(w2));
			const long double u = UNIT_RAD;
			ag_geo_frame_t frame;
			long double expected[6];
			int32_t actual[6];

			assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
			expected[0] = (m + h) * u * LEN_PER_M * powl(2.0L, AG_GEO_S0);
			expected[1] = dm * u * u * LEN_PER_M * powl(2.0L, AG_GEO_S0 + AG_GEO_S1N);
			expected[2] = (n + h) * c * u * LEN_PER_M * powl(2.0L, AG_GEO_S0);
			expected[3] = -(m + h) * s * u * u * LEN_PER_M * powl(2.0L, AG_GEO_S0 + AG_GEO_S1E);
			expected[4] =
				-0.5L * (dm * s + m * c) * u * u * u * LEN_PER_M * powl(2.0L, AG_GEO_S0 + AG_GEO_S1E + AG_GEO_S2E);
			expected[5] = 0.5L * n * s * c * u * u * LEN_PER_M * powl(2.0L, AG_GEO_QSH + AG_GEO_SQ);
			actual[0] = frame.kn0;
			actual[1] = frame.kn1;
			actual[2] = frame.ke0;
			actual[3] = frame.ke1;
			actual[4] = frame.ke2;
			actual[5] = frame.kq;
			for (size_t k = 0; k < 6; k++) {
				const long double error = fabsl((long double)actual[k] - expected[k]);

				if (error > worst[k]) {
					worst[k] = error;
				}
			}
		}
	}
	print_message(
		"          scale factors, worst error in units of the last bit: kn0 %.1f, kn1 %.1f, ke0 %.1f, "
		"ke1 %.1f, ke2 %.1f, kq %.1f\n",
		(double)worst[0], (double)worst[1], (double)worst[2], (double)worst[3], (double)worst[4], (double)worst[5]);

	/* kn0 and ke0 are about 1.5e9: 4 units are 3e-9 of the value, 0.015 mm over 5 km */
	assert_true(worst[0] <= 4.0L);
	assert_true(worst[2] <= 4.0L);
	/* The other factors only correct the first two: 1e-7 of their full scale is ample */
	assert_true(worst[1] <= 100.0L);
	assert_true(worst[3] <= 100.0L);
	assert_true(worst[4] <= 100.0L);
	assert_true(worst[5] <= 100.0L);
}

static void test_frame_init_rejects_bad_origins(void** state) {
	(void)state;

	ag_geo_frame_t frame;
	ag_geo_point_t origin = POINT_E9(45000000000, 9000000000);

	assert_int_equal(ag_geo_frame_init(NULL, &origin), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_frame_init(&frame, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);

	origin.lat = AG_GEO_COORD_FRAME_LAT_MAX + 1;
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	origin.lat = -AG_GEO_COORD_FRAME_LAT_MAX - 1;
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	origin.lat = AG_GEO_COORD_FRAME_LAT_MAX;
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);

	origin.alt_mm = AG_GEO_COORD_FRAME_ALT_MAX_MM + 1;
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	origin.alt_mm = AG_GEO_COORD_FRAME_ALT_MIN_MM - 1;
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	origin.alt_mm = AG_GEO_COORD_FRAME_ALT_MAX_MM;
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);

	(void)ag_geo_point_init(&origin);
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_ERROR_INVALID_COORD);
}

/*============================================================================*/
/* DISTANCE                                                                   */
/*============================================================================*/

static void test_distance_against_geodesic(void** state) {
	(void)state;

	long double worst[3] = {0};

	for (size_t i = 0; i < ARRAY_COUNT(ref_distances); i++) {
		const ref_distance_t* ref = &ref_distances[i];
		const ag_geo_point_t origin = ref_to_point(ref->origin);
		const ag_geo_point_t a = ref_to_point(ref->a);
		const ag_geo_point_t b = ref_to_point(ref->b);
		ag_geo_frame_t frame;
		ag_geo_len_t distance = -1;
		ag_geo_len_t reverse = -1;
		uint64_t squared = 0;
		long double error;

		assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_distance(&frame, &a, &b, &distance), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_distance(&frame, &b, &a, &reverse), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_distance_squared(&frame, &a, &b, &squared), AG_GEO_COORD_SUCCESS);

		assert_int_equal(distance, reverse);
		assert_true(((uint64_t)distance * (uint64_t)distance) <= squared);
		assert_true(squared < (((uint64_t)distance + 1U) * ((uint64_t)distance + 1U)));

		error = fabsl(len_to_mm(distance) - (long double)ref->distance_um / 1000.0L);
		if (error > worst[ref->cls]) {
			worst[ref->cls] = error;
		}
	}
	print_message(
		"          distance, worst error: %.3f mm within 2.5 km of the origin, %.3f mm on 5 m steps, "
		"%.1f mm within 20 km\n",
		(double)worst[0], (double)worst[1], (double)worst[2]);
	assert_true(worst[0] <= 0.15L);
	assert_true(worst[1] <= 0.15L);
	assert_true(worst[2] <= 1.5L);
}

static void test_distance_at_a_height(void** state) {
	(void)state;

	long double worst = 0.0L;

	for (size_t i = 0; i < ARRAY_COUNT(ref_heights); i++) {
		const ref_height_t* ref = &ref_heights[i];
		ag_geo_point_t origin = ref_to_point(ref->origin);
		const ag_geo_point_t a = ref_to_point(ref->a);
		const ag_geo_point_t b = ref_to_point(ref->b);
		ag_geo_frame_t frame;
		ag_geo_len_t distance = -1;
		ag_geo_len_t at_sea_level = -1;
		long double error;

		origin.alt_mm = ref->height_mm;
		assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_distance(&frame, &a, &b, &distance), AG_GEO_COORD_SUCCESS);
		error = fabsl(len_to_mm(distance) - (long double)ref->distance_um / 1000.0L);
		if (error > worst) {
			worst = error;
		}

		/* The same pair on the ellipsoid is shorter by about height / Earth radius */
		origin.alt_mm = 0;
		assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_distance(&frame, &a, &b, &at_sea_level), AG_GEO_COORD_SUCCESS);
		if (ref->height_mm > 0) {
			const long double ratio = (long double)(distance - at_sea_level) / (long double)at_sea_level;
			const long double expected = (long double)ref->height_mm / 6371000000.0L;

			assert_true(distance > at_sea_level);
			assert_true(fabsl(ratio - expected) <= 0.02L * expected + 2e-6L);
		}
	}
	print_message("          distance at the height of the origin, worst error: %.3f mm up to 1 km\n", (double)worst);
	assert_true(worst <= 0.15L);
}

static void test_distance_of_a_point_from_itself_is_zero(void** state) {
	(void)state;

	const ag_geo_point_t origin = POINT_E9(45620000000, 9280000000);
	const ag_geo_point_t point = POINT_E9(45630000000, 9270000000);
	ag_geo_frame_t frame;
	ag_geo_len_t distance = -1;

	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_distance(&frame, &point, &point, &distance), AG_GEO_COORD_SUCCESS);
	assert_int_equal(distance, 0);
}

static void test_frame_range_and_argument_checks(void** state) {
	(void)state;

	const ag_geo_point_t origin = POINT_E9(45000000000, 9000000000);
	const ag_geo_point_t inside = {origin.lat + AG_GEO_COORD_FRAME_RANGE, origin.lon - AG_GEO_COORD_FRAME_RANGE, 0};
	const ag_geo_point_t too_north = {origin.lat + AG_GEO_COORD_FRAME_RANGE + 1, origin.lon, 0};
	const ag_geo_point_t too_west = {origin.lat, origin.lon - AG_GEO_COORD_FRAME_RANGE - 1, 0};
	ag_geo_point_t not_set;
	ag_geo_frame_t frame;
	ag_geo_vec_t vec;
	ag_geo_len_t distance = 0;
	uint64_t squared = 0;
	int32_t bearing = 0;

	(void)ag_geo_point_init(&not_set);
	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);

	/* The edge of the range is usable, one unit beyond is not */
	assert_int_equal(ag_geo_distance(&frame, &origin, &inside, &distance), AG_GEO_COORD_SUCCESS);
	assert_true(distance > 0);
	assert_int_equal(ag_geo_distance(&frame, &origin, &too_north, &distance), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_int_equal(ag_geo_distance(&frame, &too_west, &origin, &distance), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_int_equal(ag_geo_frame_project(&frame, &too_north, &vec), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_int_equal(ag_geo_bearing(&frame, &origin, &too_west, &bearing), AG_GEO_COORD_ERROR_OUT_OF_RANGE);

	assert_int_equal(ag_geo_distance(&frame, &not_set, &origin, &distance), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_frame_delta(&frame, &origin, &not_set, &vec), AG_GEO_COORD_ERROR_INVALID_COORD);

	assert_int_equal(ag_geo_distance(NULL, &origin, &inside, &distance), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_distance(&frame, NULL, &inside, &distance), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_distance(&frame, &origin, NULL, &distance), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_distance(&frame, &origin, &inside, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_distance_squared(&frame, &origin, &inside, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_distance_squared(NULL, &origin, &inside, &squared), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_frame_delta(&frame, &origin, &inside, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_frame_project(&frame, NULL, &vec), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_frame_project(&frame, &inside, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_bearing(&frame, &origin, &inside, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
}

static void test_distance_across_the_antimeridian(void** state) {
	(void)state;

	/* 0.0002 degrees of longitude at the equator, on either side of 180 degrees */
	const ag_geo_point_t origin = POINT_E9(0, 179999900000);
	const ag_geo_point_t west = POINT_E9(0, 179999900000);
	const ag_geo_point_t east = POINT_E9(0, -179999900000);
	ag_geo_frame_t frame;
	ag_geo_vec_t delta;

	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_frame_delta(&frame, &west, &east, &delta), AG_GEO_COORD_SUCCESS);

	/* 0.0002 degrees times the equatorial radius: 22.264 m eastwards */
	assert_int_equal(delta.north, 0);
	assert_true(fabsl(len_to_mm(delta.east) - 22263.898L) <= 0.1L);
}

/*============================================================================*/
/* PROJECTION                                                                 */
/*============================================================================*/

static void test_projection_preserves_distances(void** state) {
	(void)state;

	long double worst_low = 0.0L;
	long double worst_high = 0.0L;

	for (size_t i = 0; i < ARRAY_COUNT(ref_distances); i++) {
		const ref_distance_t* ref = &ref_distances[i];
		const ag_geo_point_t origin = ref_to_point(ref->origin);
		const ag_geo_point_t a = ref_to_point(ref->a);
		const ag_geo_point_t b = ref_to_point(ref->b);
		const bool high_latitude =
			(origin.lat > 61 * AG_GEO_COORD_UNITS_PER_DEG) || (origin.lat < -61 * AG_GEO_COORD_UNITS_PER_DEG);
		ag_geo_frame_t frame;
		ag_geo_vec_t pa;
		ag_geo_vec_t pb;
		long double planar;
		long double error;

		if (ref->cls == 2) {
			continue;
		}
		assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_frame_project(&frame, &a, &pa), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_frame_project(&frame, &b, &pb), AG_GEO_COORD_SUCCESS);
		planar = hypotl((long double)pa.east - (long double)pb.east, (long double)pa.north - (long double)pb.north);
		error = fabsl(len_to_mm(planar) - (long double)ref->distance_um / 1000.0L);
		if (high_latitude) {
			if (error > worst_high) {
				worst_high = error;
			}
		} else if (error > worst_low) {
			worst_low = error;
		}
	}
	print_message(
		"          planar distance within 2.5 km of the origin, worst error: %.3f mm up to 61 degrees of "
		"latitude, %.2f mm beyond\n",
		(double)worst_low, (double)worst_high);
	assert_true(worst_low <= 1.0L);
	assert_true(worst_high <= 20.0L);
}

static void test_projection_of_the_origin_and_axes(void** state) {
	(void)state;

	const ag_geo_point_t origin = POINT_E9(45620000000, 9280000000);
	const ag_geo_point_t north = POINT_E9(45621000000, 9280000000);
	const ag_geo_point_t east = POINT_E9(45620000000, 9281000000);
	ag_geo_frame_t frame;
	ag_geo_vec_t local;

	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_frame_project(&frame, &origin, &local), AG_GEO_COORD_SUCCESS);
	assert_int_equal(local.east, 0);
	assert_int_equal(local.north, 0);

	/* 0.001 degrees of latitude at 45.62 degrees is 111.144 m */
	assert_int_equal(ag_geo_frame_project(&frame, &north, &local), AG_GEO_COORD_SUCCESS);
	assert_int_equal(local.east, 0);
	assert_true(fabsl(len_to_mm(local.north) - 111143.9L) <= 0.2L);

	/* 0.001 degrees of longitude is 77.992 m, and the parallel bends very slightly northwards */
	assert_int_equal(ag_geo_frame_project(&frame, &east, &local), AG_GEO_COORD_SUCCESS);
	assert_true(fabsl(len_to_mm(local.east) - 77991.9L) <= 0.2L);
	assert_true((local.north > 0) && (len_to_mm(local.north) < 1.0L));
}

/*============================================================================*/
/* BEARING                                                                    */
/*============================================================================*/

static void test_bearing_cardinal_directions(void** state) {
	(void)state;

	const ag_geo_point_t origin = POINT_E9(45620000000, 9280000000);
	const ag_geo_point_t north = POINT_E9(45621000000, 9280000000);
	const ag_geo_point_t south = POINT_E9(45619000000, 9280000000);
	const ag_geo_point_t east = POINT_E9(45620000000, 9281000000);
	const ag_geo_point_t west = POINT_E9(45620000000, 9279000000);
	ag_geo_frame_t frame;
	int32_t bearing = -1;

	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_bearing(&frame, &origin, &north, &bearing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(bearing, 0);
	assert_int_equal(ag_geo_bearing(&frame, &origin, &east, &bearing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(bearing, 90 * AG_GEO_COORD_BEARING_PER_DEG);
	assert_int_equal(ag_geo_bearing(&frame, &origin, &south, &bearing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(bearing, 180 * AG_GEO_COORD_BEARING_PER_DEG);
	assert_int_equal(ag_geo_bearing(&frame, &origin, &west, &bearing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(bearing, 270 * AG_GEO_COORD_BEARING_PER_DEG);

	assert_int_equal(ag_geo_bearing(&frame, &origin, &origin, &bearing), AG_GEO_COORD_ERROR_DEGENERATE);
}

static void test_bearing_against_geodesic(void** state) {
	(void)state;

	long double worst_short = 0.0L;
	long double worst_long = 0.0L;

	for (size_t i = 0; i < ARRAY_COUNT(ref_distances); i++) {
		const ref_distance_t* ref = &ref_distances[i];
		const ag_geo_point_t origin = ref_to_point(ref->origin);
		const ag_geo_point_t a = ref_to_point(ref->a);
		const ag_geo_point_t b = ref_to_point(ref->b);
		ag_geo_frame_t frame;
		int32_t bearing = -1;
		long double error;

		if (ref->cls == 2) {
			continue;
		}
		assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_bearing(&frame, &a, &b, &bearing), AG_GEO_COORD_SUCCESS);
		assert_true((bearing >= 0) && (bearing < 360 * AG_GEO_COORD_BEARING_PER_DEG));

		error = fabsl((long double)bearing / (long double)AG_GEO_COORD_BEARING_PER_DEG -
					  (long double)ref->bearing_e9 / 1e9L);
		if (error > 180.0L) {
			error = 360.0L - error;
		}

		/* The components of the path are rounded to 1/16 mm, which on a short
		 * path turns the direction: 1/16 mm across 5 m is 0.0007 degrees */
		if (ref->distance_um >= 100000000) {
			if (error > worst_long) {
				worst_long = error;
			}
		} else if (ref->cls == 1) {
			if (error > worst_short) {
				worst_short = error;
			}
		} else {
			assert_true(error <= 2e-5L + atanl(62.5L / (long double)ref->distance_um) * 180.0L / PI_L);
		}
	}
	print_message("          bearing, worst error: %.5f degrees on 5 m steps, %.6f degrees on paths of 100 m or more\n",
				  (double)worst_short, (double)worst_long);
	assert_true(worst_short <= 0.0008L);
	assert_true(worst_long <= 0.00005L);
}

/*============================================================================*/
/* TRAVELLED DISTANCE                                                         */
/*============================================================================*/

static void test_path_adds_up_the_steps(void** state) {
	(void)state;

	const ag_geo_point_t origin = POINT_E9(45620000000, 9280000000);
	const ag_geo_point_t track[] = {POINT_E9(45620000000, 9280000000), POINT_E9(45620500000, 9280000000),
									POINT_E9(45620500000, 9280700000), POINT_E9(45620000000, 9280700000),
									POINT_E9(45620000000, 9280000000)};
	ag_geo_frame_t frame;
	ag_geo_path_t path;
	uint64_t expected = 0;

	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_path_init(&path), AG_GEO_COORD_SUCCESS);
	assert_true(ag_geo_path_length_mm(&path) == 0);

	/* The first position starts the path without adding length */
	assert_int_equal(ag_geo_path_add(&path, &frame, &track[0]), AG_GEO_COORD_SUCCESS);
	assert_true(ag_geo_path_length_mm(&path) == 0);

	for (size_t i = 1; i < ARRAY_COUNT(track); i++) {
		ag_geo_len_t step = 0;

		assert_int_equal(ag_geo_distance(&frame, &track[i - 1U], &track[i], &step), AG_GEO_COORD_SUCCESS);
		expected += (uint64_t)step;
		assert_int_equal(ag_geo_path_add(&path, &frame, &track[i]), AG_GEO_COORD_SUCCESS);
	}
	assert_true(path.length == expected);

	/* A rectangle of 55.57 m by 54.59 m: 220.33 m around */
	assert_true(ag_geo_path_length_mm(&path) == (expected + 8U) / 16U);
	assert_true(llabs((long long)ag_geo_path_length_mm(&path) - 220332LL) <= 1);
}

static void test_path_ignores_rejected_positions(void** state) {
	(void)state;

	const ag_geo_point_t origin = POINT_E9(45620000000, 9280000000);
	const ag_geo_point_t near = POINT_E9(45620100000, 9280000000);
	const ag_geo_point_t far = POINT_E9(47000000000, 9280000000);
	ag_geo_frame_t frame;
	ag_geo_path_t path;
	uint64_t before;

	assert_int_equal(ag_geo_frame_init(&frame, &origin), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_path_init(&path), AG_GEO_COORD_SUCCESS);

	/* A rejected first position does not start the path */
	assert_int_equal(ag_geo_path_add(&path, &frame, &far), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_false(path.has_last);

	assert_int_equal(ag_geo_path_add(&path, &frame, &origin), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_path_add(&path, &frame, &near), AG_GEO_COORD_SUCCESS);
	before = path.length;
	assert_true(before > 0);

	/* A rejected later position leaves the path where it was */
	assert_int_equal(ag_geo_path_add(&path, &frame, &far), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_true(path.length == before);
	assert_true((path.last.lat == near.lat) && (path.last.lon == near.lon));

	assert_int_equal(ag_geo_path_init(NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_path_add(NULL, &frame, &near), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_path_add(&path, NULL, &near), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_path_add(&path, &frame, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_true(ag_geo_path_length_mm(NULL) == 0);
}

int run_frame_tests(void) {
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_constants_match_their_formulas),
		cmocka_unit_test(test_frame_scale_factors),
		cmocka_unit_test(test_frame_init_rejects_bad_origins),
		cmocka_unit_test(test_distance_against_geodesic),
		cmocka_unit_test(test_distance_at_a_height),
		cmocka_unit_test(test_distance_of_a_point_from_itself_is_zero),
		cmocka_unit_test(test_frame_range_and_argument_checks),
		cmocka_unit_test(test_distance_across_the_antimeridian),
		cmocka_unit_test(test_projection_preserves_distances),
		cmocka_unit_test(test_projection_of_the_origin_and_axes),
		cmocka_unit_test(test_bearing_cardinal_directions),
		cmocka_unit_test(test_bearing_against_geodesic),
		cmocka_unit_test(test_path_adds_up_the_steps),
		cmocka_unit_test(test_path_ignores_rejected_positions),
	};

	return cmocka_run_group_tests_name("frame, distance, bearing, path", tests, NULL, NULL);
}
