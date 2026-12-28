/**
 * @file test_ag_geo_line.c
 * @brief Unit tests for ag_geo_coord: lines, sides and crossings
 */

#include "test_helpers.h"

/* A line 0.001 degrees long, heading East at 45 degrees North */
static const ag_geo_point_t line_west = {DEG_E9(45000000000), DEG_E9(9000000000), 0};
static const ag_geo_point_t line_east = {DEG_E9(45000000000), DEG_E9(9001000000), 0};

static ag_geo_line_t eastward_line(void) {
	ag_geo_line_t line;

	assert_int_equal(ag_geo_line_set(&line, &line_west, &line_east), AG_GEO_COORD_SUCCESS);
	return line;
}

/** Pointer to a temporary point at an offset from another, in ag_geo_deg_t units */
#define AT(base, dlat, dlon) (&(ag_geo_point_t){(base).lat + (dlat), (base).lon + (dlon), 0})

static ag_geo_point_t offset_from(ag_geo_point_t base, ag_geo_deg_t dlat, ag_geo_deg_t dlon) {
	base.lat += dlat;
	base.lon += dlon;
	return base;
}

/*============================================================================*/
/* SETTING A LINE                                                             */
/*============================================================================*/

static void test_line_set_and_validity(void** state) {
	(void)state;

	ag_geo_line_t line;
	ag_geo_point_t far = line_west;
	ag_geo_point_t not_set;

	assert_int_equal(ag_geo_line_init(&line), AG_GEO_COORD_SUCCESS);
	assert_false(ag_geo_line_is_valid(&line));
	assert_false(ag_geo_line_is_valid(NULL));
	assert_int_equal(ag_geo_line_init(NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);

	assert_int_equal(ag_geo_line_set(&line, &line_west, &line_east), AG_GEO_COORD_SUCCESS);
	assert_true(ag_geo_line_is_valid(&line));

	/* A refused line leaves the previous one in place */
	assert_int_equal(ag_geo_line_set(&line, &line_west, &line_west), AG_GEO_COORD_ERROR_DEGENERATE);
	far.lat += AG_GEO_COORD_LINE_RANGE + 1;
	assert_int_equal(ag_geo_line_set(&line, &line_west, &far), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	(void)ag_geo_point_init(&not_set);
	assert_int_equal(ag_geo_line_set(&line, &not_set, &line_east), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_line_set(&line, &line_west, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_line_set(NULL, &line_west, &line_east), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_true(ag_geo_line_is_valid(&line));
	assert_true(line.b.lon == line_east.lon);

	/* The ends may be exactly at the largest allowed offset */
	far.lat = line_west.lat + AG_GEO_COORD_LINE_RANGE;
	assert_int_equal(ag_geo_line_set(&line, &line_west, &far), AG_GEO_COORD_SUCCESS);
}

/*============================================================================*/
/* SIDE OF A LINE                                                             */
/*============================================================================*/

static void test_side_is_exact_to_one_unit(void** state) {
	(void)state;

	const ag_geo_line_t line = eastward_line();
	const ag_geo_point_t middle = offset_from(line_west, 0, AG_GEO_COORD_UNITS_PER_DEG / 2000);
	ag_geo_side_t side = AG_GEO_SIDE_ON;

	/* Going East, North is on the left: one unit of latitude is enough to tell */
	assert_int_equal(ag_geo_line_side(&line, AT(middle, 1, 0), &side), AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_LEFT);
	assert_int_equal(ag_geo_line_side(&line, AT(middle, -1, 0), &side), AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_RIGHT);
	assert_int_equal(ag_geo_line_side(&line, &middle, &side), AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_ON);

	/* The line is extended beyond its ends */
	assert_int_equal(ag_geo_line_side(&line, AT(line_east, 0, AG_GEO_COORD_UNITS_PER_DEG / 10), &side),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_ON);
	assert_int_equal(ag_geo_line_side(&line, AT(line_west, 1, -AG_GEO_COORD_UNITS_PER_DEG / 10), &side),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_LEFT);
}

static void test_side_swaps_with_the_direction_of_the_line(void** state) {
	(void)state;

	const ag_geo_point_t a = POINT_E9(45000000000, 9000000000);
	const ag_geo_point_t b = POINT_E9(45000700000, 9000300000); /* heading North-North-East */
	const ag_geo_point_t point = POINT_E9(45000400000, 9000000000);
	ag_geo_line_t line;
	ag_geo_side_t side = AG_GEO_SIDE_ON;

	assert_int_equal(ag_geo_line_set(&line, &a, &b), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_line_side(&line, &point, &side), AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_LEFT);

	assert_int_equal(ag_geo_line_set(&line, &b, &a), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_line_side(&line, &point, &side), AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_RIGHT);
}

static void test_side_argument_checks(void** state) {
	(void)state;

	const ag_geo_line_t line = eastward_line();
	ag_geo_line_t unset;
	ag_geo_point_t point = line_west;
	ag_geo_side_t side = AG_GEO_SIDE_ON;

	assert_int_equal(ag_geo_line_side(NULL, &point, &side), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_line_side(&line, NULL, &side), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_line_side(&line, &point, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);

	point.lon = line_west.lon - AG_GEO_COORD_LINE_RANGE - 1;
	assert_int_equal(ag_geo_line_side(&line, &point, &side), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	(void)ag_geo_point_init(&point);
	assert_int_equal(ag_geo_line_side(&line, &point, &side), AG_GEO_COORD_ERROR_INVALID_COORD);

	(void)ag_geo_line_init(&unset);
	assert_int_equal(ag_geo_line_side(&unset, &line_west, &side), AG_GEO_COORD_ERROR_INVALID_COORD);
	unset.a = line_west;
	unset.b = line_west;
	assert_int_equal(ag_geo_line_side(&unset, &line_west, &side), AG_GEO_COORD_ERROR_DEGENERATE);
}

/*============================================================================*/
/* CROSSING                                                                   */
/*============================================================================*/

static void test_crossing_against_reference(void** state) {
	(void)state;

	static const ag_geo_crossing_dir_t directions[] = {AG_GEO_CROSSING_NONE, AG_GEO_CROSSING_LEFT_TO_RIGHT,
													   AG_GEO_CROSSING_RIGHT_TO_LEFT};
	double worst_low = 0.0;
	double worst_high = 0.0;

	for (size_t i = 0; i < ARRAY_COUNT(ref_crossings); i++) {
		const ref_crossing_t* ref = &ref_crossings[i];
		const ag_geo_point_t a = ref_to_point(ref->a);
		const ag_geo_point_t b = ref_to_point(ref->b);
		const ag_geo_point_t from = ref_to_point(ref->from);
		const ag_geo_point_t to = ref_to_point(ref->to);
		const bool high_latitude = (a.lat > 61 * AG_GEO_COORD_UNITS_PER_DEG) || (a.lat < -61 * AG_GEO_COORD_UNITS_PER_DEG);
		ag_geo_line_t line;
		ag_geo_crossing_t crossing = {AG_GEO_CROSSING_LEFT_TO_RIGHT, 12345};

		assert_int_equal(ag_geo_line_set(&line, &a, &b), AG_GEO_COORD_SUCCESS);
		assert_int_equal(ag_geo_line_crossing(&line, &from, &to, &crossing), AG_GEO_COORD_SUCCESS);
		assert_int_equal(crossing.direction, directions[ref->direction]);
		if (ref->direction == 0) {
			assert_true(crossing.fraction == 0);
		} else {
			const double error = fabs((double)crossing.fraction - (double)ref->fraction) / 4294967296.0;

			if (high_latitude) {
				if (error > worst_high) {
					worst_high = error;
				}
			} else if (error > worst_low) {
				worst_low = error;
			}
		}
	}

	/* Line and path are taken as straight in latitude and longitude. The error
	 * grows with their length and towards the poles: here lines are up to 30 m
	 * long, steps up to 12 m, and the cases beyond 61 degrees are at 79 degrees. */
	print_message("          crossing position between two fixes, worst error: %.1e of the step up to 61 degrees of "
				  "latitude, %.1e beyond\n",
				  worst_low, worst_high);
	assert_true(worst_low <= 3e-5);
	assert_true(worst_high <= 6e-5);
}

static void test_crossing_direction_and_fraction(void** state) {
	(void)state;

	const ag_geo_line_t line = eastward_line();
	const ag_geo_point_t middle = offset_from(line_west, 0, AG_GEO_COORD_UNITS_PER_DEG / 2000);
	const ag_geo_point_t north = offset_from(middle, 300, 40);
	const ag_geo_point_t south = offset_from(middle, -100, -20);
	ag_geo_crossing_t crossing;

	/* From the left (North) to the right (South), three quarters of the way */
	assert_int_equal(ag_geo_line_crossing(&line, &north, &south, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_LEFT_TO_RIGHT);
	assert_true(crossing.fraction == UINT32_C(0xC0000000));
	assert_int_equal(ag_geo_crossing_offset(&crossing, 100000), 75000);

	assert_int_equal(ag_geo_line_crossing(&line, &south, &north, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_RIGHT_TO_LEFT);
	assert_true(crossing.fraction == UINT32_C(0x40000000));
	assert_int_equal(ag_geo_crossing_offset(&crossing, 100000), 25000);

	/* Both fixes on the same side, however close to the line */
	assert_int_equal(ag_geo_line_crossing(&line, &north, AT(middle, 1, 0), &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);
	assert_true(crossing.fraction == 0);
	assert_int_equal(ag_geo_crossing_offset(&crossing, 100000), 0);
	assert_int_equal(ag_geo_crossing_offset(NULL, 100000), 0);
}

static void test_crossing_is_counted_once(void** state) {
	(void)state;

	const ag_geo_line_t line = eastward_line();
	const ag_geo_point_t middle = offset_from(line_west, 0, AG_GEO_COORD_UNITS_PER_DEG / 2000);
	const ag_geo_point_t before = offset_from(middle, 200, 0);
	const ag_geo_point_t after = offset_from(middle, -200, 0);
	ag_geo_crossing_t crossing;

	/* A fix exactly on the line belongs to the step that arrives on it... */
	assert_int_equal(ag_geo_line_crossing(&line, &before, &middle, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_LEFT_TO_RIGHT);
	assert_true(crossing.fraction == UINT32_MAX);
	assert_int_equal(ag_geo_crossing_offset(&crossing, 1000), 1000);

	/* ...and not to the step that leaves it */
	assert_int_equal(ag_geo_line_crossing(&line, &middle, &after, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);

	/* Standing still, on the line or beside it, is not a crossing */
	assert_int_equal(ag_geo_line_crossing(&line, &middle, &middle, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);
	assert_int_equal(ag_geo_line_crossing(&line, &before, &before, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);

	/* Neither is moving along the line */
	assert_int_equal(ag_geo_line_crossing(&line, &line_west, &middle, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);
}

static void test_crossing_only_between_the_ends(void** state) {
	(void)state;

	const ag_geo_line_t line = eastward_line();
	ag_geo_crossing_t crossing;

	/* Straight through each end: the ends belong to the line */
	assert_int_equal(ag_geo_line_crossing(&line, AT(line_west, 50, 0), AT(line_west, -50, 0), &crossing),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_LEFT_TO_RIGHT);
	assert_int_equal(ag_geo_line_crossing(&line, AT(line_east, -50, 0), AT(line_east, 50, 0), &crossing),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_RIGHT_TO_LEFT);

	/* One unit of longitude beyond each end: the extension of the line is crossed, the line is not */
	assert_int_equal(ag_geo_line_crossing(&line, AT(line_west, 50, -1), AT(line_west, -50, -1), &crossing),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);
	assert_int_equal(ag_geo_line_crossing(&line, AT(line_east, 50, 1), AT(line_east, -50, 1), &crossing),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);

	/* An oblique path that passes the end on the outside */
	assert_int_equal(ag_geo_line_crossing(&line, AT(line_east, 50, -40), AT(line_east, -50, 60), &crossing),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_NONE);
	assert_int_equal(ag_geo_line_crossing(&line, AT(line_east, 50, -60), AT(line_east, -50, 40), &crossing),
					 AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_LEFT_TO_RIGHT);
}

static void test_crossing_across_the_antimeridian(void** state) {
	(void)state;

	/* A line heading North along the 180th meridian, crossed from West (179.9999 E) to East (179.9999 W) */
	const ag_geo_point_t a = POINT_E9(-10000000, 180000000000);
	const ag_geo_point_t b = POINT_E9(10000000, -180000000000);
	const ag_geo_point_t west = POINT_E9(0, 179999900000);
	const ag_geo_point_t east = POINT_E9(0, -179999700000);
	ag_geo_line_t line;
	ag_geo_crossing_t crossing;

	assert_int_equal(ag_geo_line_set(&line, &a, &b), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_line_crossing(&line, &west, &east, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_LEFT_TO_RIGHT);
	assert_true(crossing.fraction == UINT32_C(0x40000000));

	assert_int_equal(ag_geo_line_crossing(&line, &east, &west, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_RIGHT_TO_LEFT);
	assert_true(crossing.fraction == UINT32_C(0xC0000000));
}

static void test_crossing_at_the_edge_of_the_range(void** state) {
	(void)state;

	/* The longest line and the farthest fixes allowed: the products must not overflow */
	const ag_geo_point_t a = POINT_E9(10000000000, 20000000000);
	const ag_geo_point_t b = {a.lat + AG_GEO_COORD_LINE_RANGE, a.lon + AG_GEO_COORD_LINE_RANGE, 0};
	const ag_geo_point_t left = {a.lat + AG_GEO_COORD_LINE_RANGE, a.lon - AG_GEO_COORD_LINE_RANGE, 0};
	const ag_geo_point_t right = {a.lat - AG_GEO_COORD_LINE_RANGE, a.lon + AG_GEO_COORD_LINE_RANGE, 0};
	ag_geo_line_t line;
	ag_geo_crossing_t crossing;
	ag_geo_side_t side = AG_GEO_SIDE_ON;

	assert_int_equal(ag_geo_line_set(&line, &a, &b), AG_GEO_COORD_SUCCESS);
	assert_int_equal(ag_geo_line_side(&line, &left, &side), AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_LEFT);
	assert_int_equal(ag_geo_line_side(&line, &right, &side), AG_GEO_COORD_SUCCESS);
	assert_int_equal(side, AG_GEO_SIDE_RIGHT);

	/* The path from one corner to the other passes exactly through the first end of the line */
	assert_int_equal(ag_geo_line_crossing(&line, &left, &right, &crossing), AG_GEO_COORD_SUCCESS);
	assert_int_equal(crossing.direction, AG_GEO_CROSSING_LEFT_TO_RIGHT);
	assert_true(crossing.fraction == UINT32_C(0x80000000));
}

static void test_crossing_argument_checks(void** state) {
	(void)state;

	const ag_geo_line_t line = eastward_line();
	const ag_geo_point_t near = offset_from(line_west, 10, 10);
	ag_geo_point_t far = line_west;
	ag_geo_point_t not_set;
	ag_geo_line_t degenerate = line;
	ag_geo_crossing_t crossing;

	assert_int_equal(ag_geo_line_crossing(NULL, &near, &near, &crossing), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_line_crossing(&line, NULL, &near, &crossing), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_line_crossing(&line, &near, NULL, &crossing), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_line_crossing(&line, &near, &near, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);

	far.lat -= AG_GEO_COORD_LINE_RANGE + 1;
	assert_int_equal(ag_geo_line_crossing(&line, &far, &near, &crossing), AG_GEO_COORD_ERROR_OUT_OF_RANGE);
	assert_int_equal(ag_geo_line_crossing(&line, &near, &far, &crossing), AG_GEO_COORD_ERROR_OUT_OF_RANGE);

	(void)ag_geo_point_init(&not_set);
	assert_int_equal(ag_geo_line_crossing(&line, &not_set, &near, &crossing), AG_GEO_COORD_ERROR_INVALID_COORD);

	degenerate.b = degenerate.a;
	assert_int_equal(ag_geo_line_crossing(&degenerate, &near, &near, &crossing), AG_GEO_COORD_ERROR_DEGENERATE);
}

int run_line_tests(void) {
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_line_set_and_validity),
		cmocka_unit_test(test_side_is_exact_to_one_unit),
		cmocka_unit_test(test_side_swaps_with_the_direction_of_the_line),
		cmocka_unit_test(test_side_argument_checks),
		cmocka_unit_test(test_crossing_against_reference),
		cmocka_unit_test(test_crossing_direction_and_fraction),
		cmocka_unit_test(test_crossing_is_counted_once),
		cmocka_unit_test(test_crossing_only_between_the_ends),
		cmocka_unit_test(test_crossing_across_the_antimeridian),
		cmocka_unit_test(test_crossing_at_the_edge_of_the_range),
		cmocka_unit_test(test_crossing_argument_checks),
	};

	return cmocka_run_group_tests_name("lines and crossings", tests, NULL, NULL);
}
