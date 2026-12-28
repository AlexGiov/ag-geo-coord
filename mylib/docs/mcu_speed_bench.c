/**
 * @file mcu_speed_bench.c
 * @brief Calculation kernels timed by mcu_speed_bench.py for gnss-coordinate-handling.md
 *
 * The same algorithm is written three times: fixed-point with 64-bit products, float and double.
 * Coordinates are int32 in 1e-7 degrees; distances are in 1/16 mm (fixed-point) or mm (floating
 * point). This file is a measurement aid, not part of the library.
 */

#include <math.h>
#include <stdint.h>

typedef struct {
	int32_t lat;
	int32_t lon;
} point_t;

/* Q formats of the fixed-point scale factors (must match mcu_speed_bench.py) */
#define S0 23  /* kn0, ke0: output units per input unit */
#define S1N 35 /* kn1: extra fractional bits of the first-order north term */
#define S1E 29 /* ke1: extra fractional bits of the first-order east term */
#define S2E 30 /* ke2: extra fractional bits of the second-order east term */

/* Rounding arithmetic right shift (relies on GCC's arithmetic shift of negative values) */
#define RSHR(x, s) (((x) + ((int64_t)1 << ((s)-1))) >> (s))

typedef struct {
	int32_t lat0;
	int32_t kn0, kn1, ke0, ke1, ke2;
} frame_fx_t;

typedef struct {
	int32_t lat0;
	float kn0, kn1, ke0, ke1, ke2;
} frame_f32_t;

typedef struct {
	int32_t lat0;
	double kn0, kn1, ke0, ke1, ke2;
} frame_f64_t;

/*============================================================================*/
/* Integer square roots                                                       */
/*============================================================================*/

static uint32_t isqrt32(uint32_t x) {
	uint32_t m, y = 0, b;

	if (x == 0) {
		return 0;
	}
	m = 1UL << ((31 - (unsigned)__builtin_clz(x)) & ~1U);
	while (m != 0) {
		b = y + m;
		y >>= 1;
		if (x >= b) {
			x -= b;
			y += m;
		}
		m >>= 2;
	}
	return y;
}

/* One result bit per iteration, all in 64 bits */
uint32_t isqrt64_bitwise(uint64_t x) {
	uint64_t m, y = 0, b;

	if (x == 0) {
		return 0;
	}
	m = 1ULL << ((63 - (unsigned)__builtin_clzll(x)) & ~1U);
	while (m != 0) {
		b = y + m;
		y >>= 1;
		if (x >= b) {
			x -= b;
			y += m;
		}
		m >>= 2;
	}
	return (uint32_t)y;
}

/* Upper half by 32-bit square root, lower half by one 32-bit division (Zimmermann's sqrtrem) */
uint32_t isqrt64_split(uint64_t x) {
	uint32_t hi = (uint32_t)(x >> 32);
	unsigned sh;
	uint64_t xn;
	uint32_t h, l, s1, r1, a1, a0, num, q, u, s;
	int64_t r;

	if (hi == 0) {
		return isqrt32((uint32_t)x);
	}
	sh = (unsigned)__builtin_clz(hi) & ~1U;
	xn = x << sh;
	h = (uint32_t)(xn >> 32);
	l = (uint32_t)xn;
	s1 = isqrt32(h);
	r1 = h - s1 * s1;
	a1 = l >> 16;
	a0 = l & 0xFFFFU;
	num = (r1 << 15) | (a1 >> 1);
	q = num / s1;
	u = ((num - q * s1) << 1) | (a1 & 1U);
	s = (s1 << 16) + q;
	r = (int64_t)(((uint64_t)u << 16) | a0) - (int64_t)((uint64_t)q * q);
	if (r < 0) {
		s -= 1;
	}
	return s >> (sh >> 1);
}

/*============================================================================*/
/* Distance: fixed-point                                                      */
/*============================================================================*/

static inline void delta_fx(const frame_fx_t* f, const point_t* a, const point_t* b, int32_t* e, int32_t* n) {
	int32_t d = ((a->lat - f->lat0) + (b->lat - f->lat0)) >> 1;
	int32_t kn = f->kn0 + (int32_t)RSHR((int64_t)f->kn1 * d, S1N);
	int32_t inner = f->ke1 + (int32_t)RSHR((int64_t)f->ke2 * d, S2E);
	int32_t ke = f->ke0 + (int32_t)RSHR((int64_t)inner * d, S1E);

	*n = (int32_t)RSHR((int64_t)(b->lat - a->lat) * kn, S0);
	*e = (int32_t)RSHR((int64_t)(b->lon - a->lon) * ke, S0);
}

uint64_t dist2_fx(const frame_fx_t* f, const point_t* a, const point_t* b) {
	int32_t e, n;

	delta_fx(f, a, b, &e, &n);
	return (uint64_t)((int64_t)n * n) + (uint64_t)((int64_t)e * e);
}

uint32_t dist_fx(const frame_fx_t* f, const point_t* a, const point_t* b) {
	return isqrt64_split(dist2_fx(f, a, b));
}

uint32_t dist_fx_bitwise(const frame_fx_t* f, const point_t* a, const point_t* b) {
	return isqrt64_bitwise(dist2_fx(f, a, b));
}

/*============================================================================*/
/* Distance: float and double                                                 */
/*============================================================================*/

float dist2_f32(const frame_f32_t* f, const point_t* a, const point_t* b) {
	float d = (float)(((a->lat - f->lat0) + (b->lat - f->lat0)) >> 1);
	float kn = f->kn0 + f->kn1 * d;
	float ke = f->ke0 + (f->ke1 + f->ke2 * d) * d;
	float n = (float)(b->lat - a->lat) * kn;
	float e = (float)(b->lon - a->lon) * ke;

	return n * n + e * e;
}

float dist_f32(const frame_f32_t* f, const point_t* a, const point_t* b) {
	return sqrtf(dist2_f32(f, a, b));
}

double dist_f64(const frame_f64_t* f, const point_t* a, const point_t* b) {
	double d = (double)(((a->lat - f->lat0) + (b->lat - f->lat0)) >> 1);
	double kn = f->kn0 + f->kn1 * d;
	double ke = f->ke0 + (f->ke1 + f->ke2 * d) * d;
	double n = (double)(b->lat - a->lat) * kn;
	double e = (double)(b->lon - a->lon) * ke;

	return sqrt(n * n + e * e);
}

/*============================================================================*/
/* Timing gate: side of a fix, and crossing time                              */
/*============================================================================*/

typedef struct {
	point_t a;
	int32_t dlat, dlon;
} gate_fx_t;

typedef struct {
	point_t a;
	float dlat, dlon;
} gate_f32_t;

int64_t side_fx(const gate_fx_t* g, const point_t* p) {
	return (int64_t)g->dlon * (p->lat - g->a.lat) - (int64_t)g->dlat * (p->lon - g->a.lon);
}

float side_f32(const gate_f32_t* g, const point_t* p) {
	return g->dlon * (float)(p->lat - g->a.lat) - g->dlat * (float)(p->lon - g->a.lon);
}

int32_t cross_time_fx(int64_t o1, int64_t o2, int32_t dt_us) {
	return (int32_t)((o1 * dt_us) / (o1 - o2));
}

float cross_time_f32(float o1, float o2, float dt_us) {
	return dt_us * o1 / (o1 - o2);
}

/*============================================================================*/
/* Library primitives, exposed to check the cycle model against published data */
/*============================================================================*/

float prim_fmul(float a, float b) {
	return a * b;
}

float prim_fadd(float a, float b) {
	return a + b;
}

float prim_fdiv(float a, float b) {
	return a / b;
}

float prim_fsqrt(float a) {
	return sqrtf(a);
}

double prim_dmul(double a, double b) {
	return a * b;
}

double prim_dadd(double a, double b) {
	return a + b;
}

int64_t prim_lmul(int32_t a, int32_t b) {
	return (int64_t)a * b;
}
