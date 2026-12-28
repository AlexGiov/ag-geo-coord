/**
 * @file test_ag_geo_coord.c
 * @brief Unit tests for ag_geo_coord library
 *
 * This demonstrates basic unit testing with cmocka.
 */

#include <cmocka.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

#include "ag_geo_coord.h"

/* Test fixtures */
static int setup(void** state) {
	(void)state; /* unused */
	return 0;
}

static int teardown(void** state) {
	(void)state; /* unused */
	return 0;
}

/* Test: dummy test does nothing */
static void test_dummy(void** state) {
	(void)state; /* unused */

	assert_int_equal(0, 0);
}

/* Main test runner */
int main(void) {
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_dummy),
	};

	return cmocka_run_group_tests(tests, setup, teardown);
}
