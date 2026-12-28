/**
 * @file test_ag_geo_area.c
 * @brief Unit tests for ag_geo_coord: rectangles and polygons
 */

#include "test_helpers.h"

static bool rect_has(const ag_geo_rect_t* rect, ag_geo_point_t point) {
	bool inside = false;

	assert_int_equal(ag_geo_rect_contains(rect, &point, &inside), AG_GEO_COORD_SUCCESS);
	return inside;
}

static bool polygon_has(const ag_geo_point_t* vertices, size_t count, ag_geo_point_t point) {
	bool inside = false;

	assert_int_equal(ag_geo_polygon_contains(vertices, count, &point, &inside), AG_GEO_COORD_SUCCESS);
	return inside;
}

/*============================================================================*/
/* RECTANGLES                                                                 */
/*============================================================================*/

static void test_rect_set_and_validity(void** state) {
	(void)state;

	const ag_geo_point_t a = POINT_E9(45000000000, 9000000000);
	const ag_geo_point_t c = POINT_E9(45010000000, 9020000000);
	ag_geo_point_t not_set;
	ag_geo_rect_t rect;

	assert_int_equal(ag_geo_rect_init(&rect), AG_GEO_COORD_SUCCESS);
	assert_false(ag_geo_rect_is_valid(&rect));
	assert_false(ag_geo_rect_is_valid(NULL));
	assert_int_equal(ag_geo_rect_init(NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);

	assert_int_equal(ag_geo_rect_set(&rect, &a, &c), AG_GEO_COORD_SUCCESS);
	assert_true(ag_geo_rect_is_valid(&rect));

	(void)ag_geo_point_init(&not_set);
	assert_int_equal(ag_geo_rect_set(&rect, &a, &not_set), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_rect_set(&rect, NULL, &c), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_rect_set(NULL, &a, &c), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_true(ag_geo_rect_is_valid(&rect));

	/* The new corners may be read from the rectangle itself, here swapped */
	assert_int_equal(ag_geo_rect_set(&rect, &rect.corner_c, &rect.corner_a), AG_GEO_COORD_SUCCESS);
	assert_true((rect.corner_a.lat == c.lat) && (rect.corner_a.lon == c.lon));
	assert_true((rect.corner_c.lat == a.lat) && (rect.corner_c.lon == a.lon));
}

static void test_rect_contains_with_border(void** state) {
	(void)state;

	const ag_geo_point_t sw = POINT_E9(45000000000, 9000000000);
	const ag_geo_point_t ne = POINT_E9(45010000000, 9020000000);
	const ag_geo_point_t nw = POINT_E9(45010000000, 9000000000);
	const ag_geo_point_t se = POINT_E9(45000000000, 9020000000);
	const ag_geo_point_t* const corners[][2] = {{&sw, &ne}, {&ne, &sw}, {&nw, &se}, {&se, &nw}};

	/* The same rectangle, whichever pair of opposite corners describes it */
	for (size_t i = 0; i < ARRAY_COUNT(corners); i++) {
		ag_geo_rect_t rect;

		assert_int_equal(ag_geo_rect_set(&rect, corners[i][0], corners[i][1]), AG_GEO_COORD_SUCCESS);
		assert_true(rect_has(&rect, POINT_E9(45005000000, 9010000000)));
		assert_true(rect_has(&rect, sw));
		assert_true(rect_has(&rect, ne));
		assert_true(rect_has(&rect, nw));
		assert_true(rect_has(&rect, se));

		/* One unit outside each side */
		assert_false(rect_has(&rect, (ag_geo_point_t){sw.lat - 1, sw.lon, 0}));
		assert_false(rect_has(&rect, (ag_geo_point_t){sw.lat, sw.lon - 1, 0}));
		assert_false(rect_has(&rect, (ag_geo_point_t){ne.lat + 1, ne.lon, 0}));
		assert_false(rect_has(&rect, (ag_geo_point_t){ne.lat, ne.lon + 1, 0}));
	}
}

static void test_rect_across_the_antimeridian(void** state) {
	(void)state;

	const ag_geo_point_t west = POINT_E9(-1000000000, 179900000000);
	const ag_geo_point_t east = POINT_E9(1000000000, -179900000000);
	ag_geo_rect_t rect;

	/* 0.2 degrees wide across 180 degrees, not 359.8 degrees wide the other way */
	assert_int_equal(ag_geo_rect_set(&rect, &west, &east), AG_GEO_COORD_SUCCESS);
	assert_true(rect_has(&rect, POINT_E9(0, 180000000000)));
	assert_true(rect_has(&rect, POINT_E9(0, -180000000000)));
	assert_true(rect_has(&rect, POINT_E9(500000000, 179950000000)));
	assert_true(rect_has(&rect, POINT_E9(-500000000, -179950000000)));
	assert_false(rect_has(&rect, POINT_E9(0, 0)));
	assert_false(rect_has(&rect, POINT_E9(0, 179800000000)));
	assert_false(rect_has(&rect, POINT_E9(0, -179800000000)));
}

static void test_rect_contains_argument_checks(void** state) {
	(void)state;

	const ag_geo_point_t a = POINT_E9(45000000000, 9000000000);
	const ag_geo_point_t c = POINT_E9(45010000000, 9020000000);
	ag_geo_point_t not_set;
	ag_geo_rect_t rect;
	ag_geo_rect_t unset;
	bool inside = false;

	assert_int_equal(ag_geo_rect_set(&rect, &a, &c), AG_GEO_COORD_SUCCESS);
	(void)ag_geo_rect_init(&unset);
	(void)ag_geo_point_init(&not_set);

	assert_int_equal(ag_geo_rect_contains(NULL, &a, &inside), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_rect_contains(&rect, NULL, &inside), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_rect_contains(&rect, &a, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_rect_contains(&unset, &a, &inside), AG_GEO_COORD_ERROR_INVALID_COORD);
	assert_int_equal(ag_geo_rect_contains(&rect, &not_set, &inside), AG_GEO_COORD_ERROR_INVALID_COORD);
}

/*============================================================================*/
/* POLYGONS                                                                   */
/*============================================================================*/

/* A square of 0.002 degrees, listed counter-clockwise from the South-West corner */
static const ag_geo_point_t square[] = {
	{DEG_E9(45000000000), DEG_E9(9000000000), 0},
	{DEG_E9(45000000000), DEG_E9(9002000000), 0},
	{DEG_E9(45002000000), DEG_E9(9002000000), 0},
	{DEG_E9(45002000000), DEG_E9(9000000000), 0},
};

/* An L: the square above without its North-East quarter */
static const ag_geo_point_t ell[] = {
	{DEG_E9(45000000000), DEG_E9(9000000000), 0}, {DEG_E9(45000000000), DEG_E9(9002000000), 0},
	{DEG_E9(45001000000), DEG_E9(9002000000), 0}, {DEG_E9(45001000000), DEG_E9(9001000000), 0},
	{DEG_E9(45002000000), DEG_E9(9001000000), 0}, {DEG_E9(45002000000), DEG_E9(9000000000), 0},
};

static void test_polygon_square(void** state) {
	(void)state;

	ag_geo_point_t reversed[ARRAY_COUNT(square)];

	for (size_t i = 0; i < ARRAY_COUNT(square); i++) {
		reversed[i] = square[ARRAY_COUNT(square) - 1U - i];
	}

	/* The result does not depend on the direction in which the vertices are listed */
	for (int pass = 0; pass < 2; pass++) {
		const ag_geo_point_t* vertices = (pass == 0) ? square : reversed;
		const size_t count = ARRAY_COUNT(square);

		assert_true(polygon_has(vertices, count, POINT_E9(45001000000, 9001000000)));
		assert_true(polygon_has(vertices, count, (ag_geo_point_t){square[0].lat + 1, square[0].lon + 1, 0}));
		assert_true(polygon_has(vertices, count, (ag_geo_point_t){square[2].lat - 1, square[2].lon - 1, 0}));

		assert_false(polygon_has(vertices, count, POINT_E9(45003000000, 9001000000)));
		assert_false(polygon_has(vertices, count, POINT_E9(44999000000, 9001000000)));
		assert_false(polygon_has(vertices, count, POINT_E9(45001000000, 9003000000)));
		assert_false(polygon_has(vertices, count, POINT_E9(45001000000, 8999000000)));
		assert_false(polygon_has(vertices, count, (ag_geo_point_t){square[0].lat - 1, square[0].lon + 5, 0}));
		assert_false(polygon_has(vertices, count, (ag_geo_point_t){square[1].lat + 5, square[1].lon + 1, 0}));
	}
}

static void test_polygon_border_is_inside(void** state) {
	(void)state;

	for (size_t i = 0; i < ARRAY_COUNT(square); i++) {
		const ag_geo_point_t* next = &square[(i + 1U) % ARRAY_COUNT(square)];
		const ag_geo_point_t middle = {(square[i].lat + next->lat) / 2, (square[i].lon + next->lon) / 2, 0};

		assert_true(polygon_has(square, ARRAY_COUNT(square), square[i]));
		assert_true(polygon_has(square, ARRAY_COUNT(square), middle));
	}

	/* On the line through an edge, but beyond its end: outside */
	assert_false(polygon_has(square, ARRAY_COUNT(square), (ag_geo_point_t){square[0].lat, square[0].lon - 1, 0}));
	assert_false(polygon_has(square, ARRAY_COUNT(square), (ag_geo_point_t){square[2].lat + 1, square[2].lon, 0}));
}

static void test_polygon_concave(void** state) {
	(void)state;

	const size_t count = ARRAY_COUNT(ell);

	assert_true(polygon_has(ell, count, POINT_E9(45000500000, 9000500000)));
	assert_true(polygon_has(ell, count, POINT_E9(45000500000, 9001500000)));
	assert_true(polygon_has(ell, count, POINT_E9(45001500000, 9000500000)));

	/* The missing quarter, and the inner corner that bounds it */
	assert_false(polygon_has(ell, count, POINT_E9(45001500000, 9001500000)));
	assert_false(polygon_has(ell, count, (ag_geo_point_t){ell[3].lat + 1, ell[3].lon + 1, 0}));
	assert_true(polygon_has(ell, count, ell[3]));
	assert_true(polygon_has(ell, count, (ag_geo_point_t){ell[3].lat - 1, ell[3].lon - 1, 0}));
}

static void test_polygon_ray_through_vertices(void** state) {
	(void)state;

	/* A diamond: the ray going East from these points passes exactly through a vertex */
	static const ag_geo_point_t diamond[] = {
		{DEG_E9(45000000000), DEG_E9(9001000000), 0},
		{DEG_E9(45001000000), DEG_E9(9002000000), 0},
		{DEG_E9(45002000000), DEG_E9(9001000000), 0},
		{DEG_E9(45001000000), DEG_E9(9000000000), 0},
	};
	const size_t count = ARRAY_COUNT(diamond);

	/* At the latitude of the East and West vertices */
	assert_true(polygon_has(diamond, count, POINT_E9(45001000000, 9001000000)));
	assert_false(polygon_has(diamond, count, POINT_E9(45001000000, 8999000000)));
	assert_false(polygon_has(diamond, count, POINT_E9(45001000000, 9003000000)));

	/* At the latitude of the South and North vertices, to their West: the ray only touches the polygon */
	assert_false(polygon_has(diamond, count, POINT_E9(45000000000, 9000000000)));
	assert_false(polygon_has(diamond, count, POINT_E9(45002000000, 9000000000)));

	/* At the latitude of an L-shaped inner edge, which lies along the ray */
	assert_true(polygon_has(ell, ARRAY_COUNT(ell), POINT_E9(45001000000, 9000500000)));
	assert_false(polygon_has(ell, ARRAY_COUNT(ell), POINT_E9(45001000000, 8999500000)));
	assert_false(polygon_has(ell, ARRAY_COUNT(ell), POINT_E9(45002000000, 8999500000)));
}

static void test_polygon_argument_checks(void** state) {
	(void)state;

	const ag_geo_point_t inside_point = POINT_E9(45001000000, 9001000000);
	ag_geo_point_t far = inside_point;
	ag_geo_point_t broken[ARRAY_COUNT(square)];
	ag_geo_point_t not_set;
	bool inside = false;

	assert_int_equal(ag_geo_polygon_contains(NULL, 4, &inside_point, &inside), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_polygon_contains(square, 4, NULL, &inside), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_polygon_contains(square, 4, &inside_point, NULL), AG_GEO_COORD_ERROR_INVALID_PARAM);
	assert_int_equal(ag_geo_polygon_contains(square, 2, &inside_point, &inside), AG_GEO_COORD_ERROR_INVALID_PARAM);

	/* Three vertices are enough */
	assert_int_equal(ag_geo_polygon_contains(square, 3, &inside_point, &inside), AG_GEO_COORD_SUCCESS);

	far.lon += AG_GEO_COORD_LINE_RANGE + (AG_GEO_COORD_UNITS_PER_DEG / 100);
	assert_int_equal(ag_geo_polygon_contains(square, 4, &far, &inside), AG_GEO_COORD_ERROR_OUT_OF_RANGE);

	(void)ag_geo_point_init(&not_set);
	assert_int_equal(ag_geo_polygon_contains(square, 4, &not_set, &inside), AG_GEO_COORD_ERROR_INVALID_COORD);
	for (size_t i = 0; i < ARRAY_COUNT(square); i++) {
		broken[i] = square[i];
	}
	broken[2] = not_set;
	assert_int_equal(ag_geo_polygon_contains(broken, 4, &inside_point, &inside), AG_GEO_COORD_ERROR_INVALID_COORD);
}

int run_area_tests(void) {
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_rect_set_and_validity),
		cmocka_unit_test(test_rect_contains_with_border),
		cmocka_unit_test(test_rect_across_the_antimeridian),
		cmocka_unit_test(test_rect_contains_argument_checks),
		cmocka_unit_test(test_polygon_square),
		cmocka_unit_test(test_polygon_border_is_inside),
		cmocka_unit_test(test_polygon_concave),
		cmocka_unit_test(test_polygon_ray_through_vertices),
		cmocka_unit_test(test_polygon_argument_checks),
	};

	return cmocka_run_group_tests_name("rectangles and polygons", tests, NULL, NULL);
}
