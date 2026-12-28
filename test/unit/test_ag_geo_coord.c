/**
 * @file test_ag_geo_coord.c
 * @brief Unit tests for ag_geo_coord: test runner, points and receiver formats
 *
 * The same sources are built twice, with AG_GEO_COORD_RESOLUTION 7 and 9.
 */

#include <stdio.h>
#include <string.h>

#include "test_helpers.h"

/*============================================================================*/
/* POINTS                                                                     */
/*============================================================================*/

static void test_point_init_marks_it_not_set(void** state) {
	(void)state;

	ag_geo_point_t point = POINT_E9(45000000000, 9000000000);

	assert_int_equal(ag_geo_point_init(&point), AG_GEO_COORD_SUCCESS);
	assert_false(ag_geo_point_is_valid(&point));
	assert_int_equal(ag_geo_point_init(NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_false(ag_geo_point_is_valid(NULL));
}

static void test_point_set_checks_the_limits(void** state) {
	(void)state;

	ag_geo_point_t point;
	const ag_geo_point_t before = POINT_E9(1000000000, 2000000000);

	assert_int_equal(ag_geo_point_set(&point, AG_GEO_COORD_LAT_MAX, AG_GEO_COORD_LON_MAX, 1234), AG_GEO_COORD_SUCCESS);
	assert_true(point.lat == AG_GEO_COORD_LAT_MAX);
	assert_true(point.lon == AG_GEO_COORD_LON_MAX);
	assert_int_equal(point.alt_mm, 1234);
	assert_true(ag_geo_point_is_valid(&point));
	assert_int_equal(ag_geo_point_set(&point, -AG_GEO_COORD_LAT_MAX, -AG_GEO_COORD_LON_MAX, 0), AG_GEO_COORD_SUCCESS);

	/* One unit beyond each limit is rejected and leaves the point unchanged */
	point = before;
	assert_int_equal(ag_geo_point_set(&point, AG_GEO_COORD_LAT_MAX + 1, 0, 0), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_point_set(&point, -AG_GEO_COORD_LAT_MAX - 1, 0, 0), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_point_set(&point, 0, AG_GEO_COORD_LON_MAX + 1, 0), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_point_set(&point, 0, -AG_GEO_COORD_LON_MAX - 1, 0), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_true((point.lat == before.lat) && (point.lon == before.lon));

	assert_int_equal(ag_geo_point_set(NULL, 0, 0, 0), AG_GEO_COORD_ERROR_INVALID_PARAM);
}

static void test_error_strings_are_distinct(void** state) {
	(void)state;

	const ag_geo_coord_result_t codes[] = {AG_GEO_COORD_SUCCESS,
										   AG_GEO_COORD_ERROR_INVALID_PARAM,
										   AG_GEO_COORD_ERROR_OUT_OF_RANGE,
										   AG_GEO_COORD_ERROR_INVALID_COORD,
										   AG_GEO_COORD_ERROR_DEGENERATE,
										   (ag_geo_coord_result_t)99};

	for (size_t i = 0; i < ARRAY_COUNT(codes); i++) {
		assert_non_null(ag_geo_coord_get_error_string(codes[i]));
		for (size_t j = 0; j < i; j++) {
			assert_string_not_equal(ag_geo_coord_get_error_string(codes[i]), ag_geo_coord_get_error_string(codes[j]));
		}
	}
}

static void test_length_conversions(void** state) {
	(void)state;

	assert_int_equal(ag_geo_len_from_mm(1), 16);
	assert_int_equal(ag_geo_len_from_mm(-250), -4000);
	assert_int_equal(ag_geo_len_to_mm(16), 1);
	assert_int_equal(ag_geo_len_to_mm(7), 0);
	assert_int_equal(ag_geo_len_to_mm(8), 1); /* halves round away from zero */
	assert_int_equal(ag_geo_len_to_mm(-7), 0);
	assert_int_equal(ag_geo_len_to_mm(-8), -1);
	assert_int_equal(ag_geo_len_to_mm(-24), -2);

	/* The ends of the range do not overflow */
	assert_int_equal(ag_geo_len_to_mm(INT32_MAX), 134217728);
	assert_int_equal(ag_geo_len_to_mm(INT32_MIN), -134217728);
}

/*============================================================================*/
/* U-BLOX UBX                                                                 */
/*============================================================================*/

static void test_ubx_pvt(void** state) {
	(void)state;

	ag_geo_point_t point;

	assert_int_equal(ag_geo_point_from_ubx_pvt(&point, 456200551, -92800000, 123456), AG_GEO_COORD_SUCCESS);
	assert_true(point.lat == DEG_E9(45620055100));
	assert_true(point.lon == DEG_E9(-9280000000));
	assert_int_equal(point.alt_mm, 123456);

	assert_int_equal(ag_geo_point_from_ubx_pvt(&point, 900000001, 0, 0), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_point_from_ubx_pvt(&point, 0, -1800000001, 0), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_point_from_ubx_pvt(NULL, 0, 0, 0), AG_GEO_COORD_ERROR_INVALID_PARAM);
}

static void test_ubx_hpposllh(void** state) {
	(void)state;

	ag_geo_point_t point;

	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 456200551, -92800000, 49, -50, 1000, 4),
					 AG_GEO_COORD_SUCCESS);
#if AG_GEO_COORD_RESOLUTION == 9
	assert_true(point.lat == INT64_C(45620055149));
	assert_true(point.lon == INT64_C(-9280000050));
#else
	assert_true(point.lat == 456200551); /* +0.49 units rounds down */
	assert_true(point.lon == -92800001); /* -0.50 units rounds away from zero */
#endif
	assert_int_equal(point.alt_mm, 1000); /* +0.4 mm rounds down */

	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 0, 0, 0, 0, -1000, -5), AG_GEO_COORD_SUCCESS);
	assert_int_equal(point.alt_mm, -1001);

	/* High-precision parts outside their documented range are refused */
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 0, 0, 100, 0, 0, 0), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 0, 0, 0, -100, 0, 0), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 0, 0, 0, 0, 0, 10), AG_GEO_COORD_ERROR_OUT_OF_RANGE);

	/* Fields that hold any value, as in a corrupted message, are refused without overflowing */
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, INT32_MAX, 0, 99, 0, 0, 0),
					 AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 0, INT32_MIN, 0, -99, 0, 0),
					 AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 900000000, 1800000000, 1, 0, 0, 0),
					 (AG_GEO_COORD_RESOLUTION == 9) ? AG_GEO_COORD_ERROR_INVALID_COORD : AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(NULL, 0, 0, 0, 0, 0, 0), AG_GEO_COORD_ERROR_INVALID_PARAM);

	/* The height stops at the end of its range */
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 0, 0, 0, 0, INT32_MAX, 9), AG_GEO_COORD_SUCCESS);
	assert_int_equal(point.alt_mm, INT32_MAX);
	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, 0, 0, 0, 0, INT32_MIN, -9), AG_GEO_COORD_SUCCESS);
	assert_int_equal(point.alt_mm, INT32_MIN);
}

static void test_ubx_round_trip(void** state) {
	(void)state;

	ag_geo_point_t point;
	int32_t lat;
	int32_t lon;
	int8_t lat_hp;
	int8_t lon_hp;

	assert_int_equal(ag_geo_point_from_ubx_hpposllh(&point, -451234567, 1799999999, -89, 99, 0, 0),
					 AG_GEO_COORD_SUCCESS);

	/* With the high-precision parts, the two fields add up to the stored value */
	assert_int_equal(ag_geo_point_to_ubx(&point, &lat, &lon, &lat_hp, &lon_hp), AG_GEO_COORD_SUCCESS);
#if AG_GEO_COORD_RESOLUTION == 9
	assert_int_equal(lat, -451234567);
	assert_int_equal(lat_hp, -89);
	assert_int_equal(lon, 1799999999);
	assert_int_equal(lon_hp, 99);
#else
	assert_int_equal(lat, -451234568);
	assert_int_equal(lat_hp, 0);
	assert_int_equal(lon, 1800000000);
	assert_int_equal(lon_hp, 0);
#endif

	/* Without them, the 1e-7 degree fields are rounded to the nearest */
	assert_int_equal(ag_geo_point_to_ubx(&point, &lat, &lon, NULL, NULL), AG_GEO_COORD_SUCCESS);
	assert_int_equal(lat, -451234568);
	assert_int_equal(lon, 1800000000);

	assert_int_equal(ag_geo_point_to_ubx(NULL, &lat, &lon, NULL, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_point_to_ubx(&point, NULL, &lon, NULL, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	(void)ag_geo_point_init(&point);
	assert_int_equal(ag_geo_point_to_ubx(&point, &lat, &lon, NULL, NULL), AG_GEO_COORD_ERROR_INVALID_COORD);
}

/*============================================================================*/
/* NMEA 0183                                                                  */
/*============================================================================*/

static void test_nmea_parse(void** state) {
	(void)state;

	ag_geo_deg_t value = 0;

	/* 45 degrees 37.2033 minutes = 45.620055 degrees */
	assert_int_equal(ag_geo_deg_from_nmea("4537.2033", 'N', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == DEG_E9(45620055000));
	assert_int_equal(ag_geo_deg_from_nmea("4537.2033", 's', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == DEG_E9(-45620055000));

	/* 9 degrees 16.8 minutes = 9.28 degrees; the field can end inside a sentence */
	assert_int_equal(ag_geo_deg_from_nmea("00916.8000,E,1,12", 'E', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == DEG_E9(9280000000));
	assert_int_equal(ag_geo_deg_from_nmea("00916.8*5C", 'W', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == DEG_E9(-9280000000));

	/* No decimals, and the limits */
	assert_int_equal(ag_geo_deg_from_nmea("0030", 'N', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == DEG_E9(500000000));
	assert_int_equal(ag_geo_deg_from_nmea("9000.0000", 'S', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == -AG_GEO_COORD_LAT_MAX);
	assert_int_equal(ag_geo_deg_from_nmea("18000.00", 'E', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == AG_GEO_COORD_LON_MAX);
}

static void test_nmea_parse_rounds_to_the_nearest_unit(void** state) {
	(void)state;

	ag_geo_deg_t value = 0;

	/* 0.0000001 minutes = 1.6667e-9 degrees: 2 units at 1e-9, none at 1e-7 */
	assert_int_equal(ag_geo_deg_from_nmea("0000.0000001", 'N', &value), AG_GEO_COORD_SUCCESS);
#if AG_GEO_COORD_RESOLUTION == 9
	assert_true(value == 2);
#else
	assert_true(value == 0);
#endif

	/* 0.00003 minutes = 5e-7 degrees exactly */
	assert_int_equal(ag_geo_deg_from_nmea("0000.00003", 'N', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == DEG_E9(500));

	/* Decimals beyond the ninth do not change the result */
	assert_int_equal(ag_geo_deg_from_nmea("4537.20330000099999", 'N', &value), AG_GEO_COORD_SUCCESS);
	assert_true(value == DEG_E9(45620055000));
}

static void test_nmea_parse_rejects_malformed_fields(void** state) {
	(void)state;

	ag_geo_deg_t value = 77;
	static const char* const malformed[] = {"",			"45",	   ".5",	  "4560.0",	  "45a7.0",
											"4537.20x", "4537.2 ", "-4537.2", "123456.0", "4537..2"};

	for (size_t i = 0; i < ARRAY_COUNT(malformed); i++) {
		assert_int_equal(ag_geo_deg_from_nmea(malformed[i], 'N', &value), AG_GEO_COORD_ERROR_INVALID_PARAM);
	}
	assert_int_equal(ag_geo_deg_from_nmea("4537.2033", 'X', &value), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_deg_from_nmea(NULL, 'N', &value), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_deg_from_nmea("4537.2033", 'N', NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);

	/* Well formed but beyond the limit of its hemisphere letter */
	assert_int_equal(ag_geo_deg_from_nmea("9000.0001", 'N', &value), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_deg_from_nmea("18000.0001", 'W', &value), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_deg_from_nmea("12000.0000", 'N', &value), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_true(value == 77);
}

static void test_nmea_format(void** state) {
	(void)state;

	char field[AG_GEO_COORD_NMEA_FIELD_SIZE];
	char hemisphere = '?';

	assert_int_equal(ag_geo_deg_to_nmea(DEG_E9(45620055000), false, field, sizeof(field), &hemisphere),
					 AG_GEO_COORD_SUCCESS);
	assert_string_equal(field, "4537.2033000");
	assert_int_equal(hemisphere, 'N');

	assert_int_equal(ag_geo_deg_to_nmea(DEG_E9(-9280000000), true, field, sizeof(field), &hemisphere),
					 AG_GEO_COORD_SUCCESS);
	assert_string_equal(field, "00916.8000000");
	assert_int_equal(hemisphere, 'W');

	assert_int_equal(ag_geo_deg_to_nmea(0, false, field, sizeof(field), &hemisphere), AG_GEO_COORD_SUCCESS);
	assert_string_equal(field, "0000.0000000");
	assert_int_equal(hemisphere, 'N');

	assert_int_equal(ag_geo_deg_to_nmea(-AG_GEO_COORD_LON_MAX, true, field, sizeof(field), &hemisphere),
					 AG_GEO_COORD_SUCCESS);
	assert_string_equal(field, "18000.0000000");
	assert_int_equal(hemisphere, 'W');

	/* The largest value below a whole degree does not round up into it */
	assert_int_equal(
		ag_geo_deg_to_nmea((10 * AG_GEO_COORD_UNITS_PER_DEG) - 1, false, field, sizeof(field), &hemisphere),
		AG_GEO_COORD_SUCCESS);
#if AG_GEO_COORD_RESOLUTION == 9
	assert_string_equal(field, "0959.9999999");
#else
	assert_string_equal(field, "0959.9999940");
#endif

	assert_int_equal(ag_geo_deg_to_nmea(AG_GEO_COORD_LAT_MAX + 1, false, field, sizeof(field), &hemisphere),
					 AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_deg_to_nmea(0, false, field, sizeof(field) - 1U, &hemisphere),
					 AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_deg_to_nmea(0, false, NULL, sizeof(field), &hemisphere), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_deg_to_nmea(0, false, field, sizeof(field), NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
}

static void test_nmea_round_trip(void** state) {
	(void)state;

	static const struct {
		ag_geo_deg_t value;
		bool is_longitude;
	} cases[] = {{DEG_E9(45620055100), false},
				 {DEG_E9(-33912345600), false},
				 {DEG_E9(179999999900), true},
				 {DEG_E9(-68300000100), true},
				 {DEG_E9(100), false}};

	for (size_t i = 0; i < ARRAY_COUNT(cases); i++) {
		char field[AG_GEO_COORD_NMEA_FIELD_SIZE];
		char hemisphere;
		ag_geo_deg_t back;

		assert_int_equal(ag_geo_deg_to_nmea(cases[i].value, cases[i].is_longitude, field, sizeof(field), &hemisphere),
						 AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_deg_from_nmea(field, hemisphere, &back), AG_GEO_COORD_SUCCESS);
		assert_true(back == cases[i].value);
	}
}

int run_point_and_format_tests(void) {
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_point_init_marks_it_not_set),
		cmocka_unit_test(test_point_set_checks_the_limits),
		cmocka_unit_test(test_error_strings_are_distinct),
		cmocka_unit_test(test_length_conversions),
		cmocka_unit_test(test_ubx_pvt),
		cmocka_unit_test(test_ubx_hpposllh),
		cmocka_unit_test(test_ubx_round_trip),
		cmocka_unit_test(test_nmea_parse),
		cmocka_unit_test(test_nmea_parse_rounds_to_the_nearest_unit),
		cmocka_unit_test(test_nmea_parse_rejects_malformed_fields),
		cmocka_unit_test(test_nmea_format),
		cmocka_unit_test(test_nmea_round_trip),
	};

	return cmocka_run_group_tests_name("points and formats", tests, NULL, NULL);
}

/*============================================================================*/
/* MAIN TEST RUNNER                                                           */
/*============================================================================*/

int main(void) {
	int failed = 0;

	printf("ag_geo_coord unit tests, resolution 1e-%d degrees\n", AG_GEO_COORD_RESOLUTION);
	failed += run_point_and_format_tests();
	failed += run_frame_tests();
	failed += run_line_tests();
	failed += run_area_tests();
	return failed;
}
