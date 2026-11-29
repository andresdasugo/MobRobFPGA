/*
 * ARCHIVO     : sim_sensing.c
 * DESCRIPCION : rover_sensing.h para el simulador. Genera lecturas sinteticas:
 *               ultrasonidos contra las paredes de una sala rectangular, acelerometro
 *               en reposo con ruido, ADC con bateria y corrientes aproximadas, GPS sin fix.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "rover_sensing.h"
#include "rover_port.h"
#include "sim_model.h"

/* Sala de pruebas: paredes en x = -1.5 y 3.0 m, y = -1.5 y 3.0 m */
static const double kRoom[4] = { -1.5, 3.0, -1.5, 3.0 };
static const int    kMount[ULTRASONIC_COUNT] = ULTRASONIC_MOUNT_DEG;

void Sensing_Init(void) { }

static double ray_to_walls(double x, double y, double a)
{
	double dx = cos(a), dy = sin(a), best = 1e9, t;
	if (dx > 1e-9)  { t = (kRoom[1] - x) / dx; if (t < best) best = t; }
	if (dx < -1e-9) { t = (kRoom[0] - x) / dx; if (t < best) best = t; }
	if (dy > 1e-9)  { t = (kRoom[3] - y) / dy; if (t < best) best = t; }
	if (dy < -1e-9) { t = (kRoom[2] - y) / dy; if (t < best) best = t; }
	return best;
}

void Sensing_GetSnapshot(rover_sensors_t *s)
{
	int i;
	uint32_t now = Port_TimeMs();
	memset(s, 0, sizeof(*s));
	s->t_ms = now;
	for (i = 0; i < ULTRASONIC_COUNT; ++i) {
		double a = g_sim.th + kMount[i] * M_PI / 180.0;
		double d = ray_to_walls(g_sim.x, g_sim.y, a) * 1000.0 + ((rand() % 21) - 10);
		if (d < 300) d = 300;
		if (d > ULTRASONIC_MAX_MM) d = ULTRASONIC_MAX_MM;
		s->us_mm[i] = (uint16_t)d;
		s->us_last_ms[i] = now;
		if (d < ULTRASONIC_MAX_MM) s->us_valid_mask |= (uint8_t)(1u << i);
	}
	s->us_frames = now / 100u * ULTRASONIC_COUNT;
	s->accel_ok = true;
	s->ax_g = 0.01f * (float)((rand() % 11) - 5);
	s->ay_g = 0.01f * (float)((rand() % 11) - 5);
	s->az_g = 1.0f;
	s->adc_ok = true;
	s->vbat_v = 7.6f - 0.0005f * (float)(now / 1000u);
	s->i_left_a  = 0.003f * (float)abs(g_sim.pwm[0]);
	s->i_right_a = 0.003f * (float)abs(g_sim.pwm[1]);
	s->adc_raw[0] = (uint16_t)(s->vbat_v / ADC_VBAT_DIVIDER / ADC_VREF_V * ADC_FULL_SCALE);
	s->adc_raw[1] = (uint16_t)((ADC_CURRENT_OFFSET_V + s->i_left_a  * ADC_CURRENT_V_PER_A) / ADC_VREF_V * ADC_FULL_SCALE);
	s->adc_raw[2] = (uint16_t)((ADC_CURRENT_OFFSET_V + s->i_right_a * ADC_CURRENT_V_PER_A) / ADC_VREF_V * ADC_FULL_SCALE);
}

void Sensing_GetStats(sensing_stats_t *st) { memset(st, 0, sizeof(*st)); st->accel_devid = 0xE5; }
