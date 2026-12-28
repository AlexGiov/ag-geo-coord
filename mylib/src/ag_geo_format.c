/**
 * @file ag_geo_format.c
 * @brief ag_geo_coord library - conversion from and to receiver formats
 */

#include "ag_geo_coord.h"
#include "ag_geo_coord_internal.h"

/*============================================================================*/
/* PRIVATE CONSTANTS                                                          */
/*============================================================================*/

/** Decimals of minutes read from an NMEA field: more would not change the result */
#define NMEA_DECIMALS_READ 9

/** Decimals of minutes written to an NMEA field */
#define NMEA_DECIMALS_WRITTEN 7

/** One degree in units of 10^-NMEA_DECIMALS_WRITTEN minutes */
#define NMEA_UNITS_PER_DEG INT64_C(600000000)

/*============================================================================*/
/* PRIVATE FUNCTIONS                                                          */
/*============================================================================*/

/** Integer division rounded to the nearest, halves away from zero; the divisor is positive */
static int64_t div_round(int64_t value, int64_t divisor) {
	return (value >= 0) ? ((value + (divisor / 2)) / divisor) : -((-value + (divisor / 2)) / divisor);
}

static bool is_digit(char c) { return (c >= '0') && (c <= '9'); }

/*============================================================================*/
/* U-BLOX UBX                                                                 */
/*============================================================================*/

ag_geo_coord_result_t ag_geo_point_from_ubx_pvt(ag_geo_point_t* point, int32_t lat, int32_t lon, int32_t height_mm) {
	return ag_geo_point_set(point, AG_GEO_COORD_DEG_E7(lat), AG_GEO_COORD_DEG_E7(lon), height_mm);
}

ag_geo_coord_result_t ag_geo_point_from_ubx_hpposllh(ag_geo_point_t* point, int32_t lat, int32_t lon, int8_t lat_hp,
													 int8_t lon_hp, int32_t height_mm, int8_t height_hp) {
	int64_t lat_units;
	int64_t lon_units;

	if ((lat_hp < -99) || (lat_hp > 99) || (lon_hp < -99) || (lon_hp > 99) || (height_hp < -9) || (height_hp > 9)) {
		return AG_GEO_COORD_ERROR_OUT_OF_RANGE;
	}

	/* The sums are taken in 64 bits and checked before narrowing: the fields of
	 * a corrupted message can hold any value */
#if AG_GEO_COORD_RESOLUTION == 7
	lat_units = (int64_t)lat + div_round(lat_hp, 100);
	lon_units = (int64_t)lon + div_round(lon_hp, 100);
#else
	lat_units = ((int64_t)lat * 100) + lat_hp;
	lon_units = ((int64_t)lon * 100) + lon_hp;
#endif
	if ((lat_units > AG_GEO_COORD_LAT_MAX) || (lat_units < -AG_GEO_COORD_LAT_MAX) ||
		(lon_units > AG_GEO_COORD_LON_MAX) || (lon_units < -AG_GEO_COORD_LON_MAX)) {
		return (point == NULL) ? AG_GEO_COORD_ERROR_INVALID_PARAM : AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	return ag_geo_point_set(point, (ag_geo_deg_t)lat_units, (ag_geo_deg_t)lon_units,
							ag_fixedpoint_sat_s32((int64_t)height_mm + div_round(height_hp, 10)));
}

ag_geo_coord_result_t ag_geo_point_to_ubx(const ag_geo_point_t* point, int32_t* lat, int32_t* lon, int8_t* lat_hp,
										  int8_t* lon_hp) {
	if ((point == NULL) || (lat == NULL) || (lon == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	if (!ag_geo_valid(point)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
#if AG_GEO_COORD_RESOLUTION == 7
	*lat = point->lat;
	*lon = point->lon;
	if (lat_hp != NULL) {
		*lat_hp = 0;
	}
	if (lon_hp != NULL) {
		*lon_hp = 0;
	}
#else
	/* Division truncates toward zero, so the high-precision part has the sign of the value */
	if (lat_hp != NULL) {
		*lat = (int32_t)(point->lat / 100);
		*lat_hp = (int8_t)(point->lat % 100);
	} else {
		*lat = (int32_t)div_round(point->lat, 100);
	}
	if (lon_hp != NULL) {
		*lon = (int32_t)(point->lon / 100);
		*lon_hp = (int8_t)(point->lon % 100);
	} else {
		*lon = (int32_t)div_round(point->lon, 100);
	}
#endif
	return AG_GEO_COORD_SUCCESS;
}

/*============================================================================*/
/* NMEA 0183                                                                  */
/*============================================================================*/

ag_geo_coord_result_t ag_geo_deg_from_nmea(const char* field, char hemisphere, ag_geo_deg_t* value) {
	uint32_t whole = 0;
	unsigned whole_digits = 0;
	uint64_t minutes;
	uint64_t divisor = 3;
	int64_t limit;
	int64_t units;
	bool negative;

	if ((field == NULL) || (value == NULL)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	switch (hemisphere) {
		case 'N':
		case 'n':
			limit = AG_GEO_COORD_LAT_MAX;
			negative = false;
			break;
		case 'S':
		case 's':
			limit = AG_GEO_COORD_LAT_MAX;
			negative = true;
			break;
		case 'E':
		case 'e':
			limit = AG_GEO_COORD_LON_MAX;
			negative = false;
			break;
		case 'W':
		case 'w':
			limit = AG_GEO_COORD_LON_MAX;
			negative = true;
			break;
		default:
			return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}

	/* Degrees and whole minutes: one to three digits of degrees, two of minutes */
	while (is_digit(*field)) {
		if (whole_digits == 5U) {
			return AG_GEO_COORD_ERROR_INVALID_PARAM;
		}
		whole = (whole * 10U) + (uint32_t)(*field - '0');
		whole_digits++;
		field++;
	}
	if ((whole_digits < 3U) || ((whole % 100U) >= 60U)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	minutes = whole % 100U;

	/* Decimals of minutes: the first ones are accumulated, the others only checked */
	if (*field == '.') {
		unsigned decimals = 0;

		field++;
		while (is_digit(*field)) {
			if (decimals < NMEA_DECIMALS_READ) {
				minutes = (minutes * 10U) + (uint64_t)(*field - '0');
				divisor *= 10U;
				decimals++;
			}
			field++;
		}
	}
	if ((*field != '\0') && (*field != ',') && (*field != '*')) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}

	/* One minute is 1/60 of a degree: minutes * (units per degree / 20) / 3, rounded */
	units = (int64_t)(((minutes * (uint64_t)(AG_GEO_COORD_UNITS_PER_DEG / 20)) + (divisor / 2U)) / divisor);
	units += (int64_t)(whole / 100U) * AG_GEO_COORD_UNITS_PER_DEG;
	if (units > limit) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}
	*value = (ag_geo_deg_t)(negative ? -units : units);
	return AG_GEO_COORD_SUCCESS;
}

ag_geo_coord_result_t ag_geo_deg_to_nmea(ag_geo_deg_t value, bool is_longitude, char* field, size_t size,
										 char* hemisphere) {
	const int64_t limit = is_longitude ? (int64_t)AG_GEO_COORD_LON_MAX : (int64_t)AG_GEO_COORD_LAT_MAX;
	const unsigned degree_digits = is_longitude ? 3U : 2U;
	const size_t length = degree_digits + 2U + 1U + NMEA_DECIMALS_WRITTEN;
	uint64_t magnitude;
	uint64_t rest;
	uint32_t degrees;
	uint32_t minutes;

	if ((field == NULL) || (hemisphere == NULL) || (size < AG_GEO_COORD_NMEA_FIELD_SIZE)) {
		return AG_GEO_COORD_ERROR_INVALID_PARAM;
	}
	if ((value > limit) || (value < -limit)) {
		return AG_GEO_COORD_ERROR_INVALID_COORD;
	}

	*hemisphere = is_longitude ? ((value < 0) ? 'W' : 'E') : ((value < 0) ? 'S' : 'N');
	magnitude = (uint64_t)((value < 0) ? -(int64_t)value : (int64_t)value);

	/* Whole degrees, and the rest in units of 1e-7 minutes, rounded. One unit of
	 * ag_geo_deg_t is never less than half of 1e-7 minutes, so the rounding
	 * cannot complete a degree. */
	degrees = (uint32_t)(magnitude / (uint64_t)AG_GEO_COORD_UNITS_PER_DEG);
	rest = magnitude % (uint64_t)AG_GEO_COORD_UNITS_PER_DEG;
	minutes = (uint32_t)(((rest * (uint64_t)NMEA_UNITS_PER_DEG) + ((uint64_t)AG_GEO_COORD_UNITS_PER_DEG / 2U)) /
						 (uint64_t)AG_GEO_COORD_UNITS_PER_DEG);

	/* Written from the last digit to the first: decimals, point, whole minutes, degrees */
	field[length] = '\0';
	for (size_t i = length; i > 0U; i--) {
		const size_t pos = i - 1U;

		if (pos == (degree_digits + 2U)) {
			field[pos] = '.';
		} else if (pos >= degree_digits) {
			field[pos] = (char)('0' + (minutes % 10U));
			minutes /= 10U;
		} else {
			field[pos] = (char)('0' + (degrees % 10U));
			degrees /= 10U;
		}
	}
	return AG_GEO_COORD_SUCCESS;
}
