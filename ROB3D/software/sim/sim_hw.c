/*
 * =====================================================================================
 *  ARCHIVO      : sim_hw.c
 *  DESCRIPCION  : Implementacion SIMULADA de rover_hw.h + modelo fisico del robot.
 *
 *  Modelo de cada oruga (primer orden con zona muerta y asimetria entre lados):
 *     v_ss(pwm) = 0                                  si |pwm| < zona_muerta
 *               = signo(pwm) * (|pwm| - off) / gain  en otro caso
 *     dv/dt     = (v_ss - v) / tau  + ruido
 *  Cinematica real:  v = (vL + vR)/2,   w = (vR - vL)/L_real
 *  Encoders: pulsos = distancia / (2*pi*R/N), contadores de 8 bits con reinicio por
 *  lectura y (opcional) el retardo de un periodo que introduce el registro del IP.
 * =====================================================================================
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "sim_model.h"
#include "rover_hw.h"
#include "rover_config.h"

sim_robot_t g_sim;

static double randn(void)
{
	/* Box-Muller */
	double u1 = (rand() + 1.0) / (RAND_MAX + 2.0);
	double u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

void Sim_ResetTruePose(void)
{
	g_sim.x = g_sim.y = g_sim.th = 0.0;
}

void Sim_ModelInit(void)
{
	memset(&g_sim, 0, sizeof(g_sim));
	g_sim.wheel_radius = 0.0303;     /* nominal firmware: 0.030  */
	g_sim.ticks_rev    = 340.0;      /* nominal firmware: 343    */
	g_sim.track_true   = 0.385;      /* nominal firmware: 0.372  */
	g_sim.tau          = 0.09;
	g_sim.pwm_deadzone = 48.0;
	g_sim.ff_off[0]  = 40.0;  g_sim.ff_gain[0] = 360.0;   /* izquierda */
	g_sim.ff_off[1]  = 33.0;  g_sim.ff_gain[1] = 395.0;   /* derecha   */
	g_sim.speed_noise  = 0.004;
	g_sim.encoder_delay = 1;
	srand(12345);
}

static double steady_speed(int side, double pwm)
{
	double a = fabs(pwm);
	if (a < g_sim.pwm_deadzone) return 0.0;
	return (pwm > 0 ? 1.0 : -1.0) * (a - g_sim.ff_off[side]) / g_sim.ff_gain[side];
}

void Sim_ModelStep(double dt)
{
	int s;
	double vl, vr, v, w, dist_per_tick;
	for (s = 0; s < 2; ++s) {
		double vss = steady_speed(s, (double)g_sim.pwm[s]);
		g_sim.v_side[s] += (vss - g_sim.v_side[s]) * (dt / g_sim.tau);
		if (vss != 0.0) g_sim.v_side[s] += g_sim.speed_noise * randn() * sqrt(dt);
		if (vss == 0.0 && fabs(g_sim.v_side[s]) < 0.01) g_sim.v_side[s] = 0.0;  /* friccion estatica */
	}
	vl = g_sim.v_side[0];
	vr = g_sim.v_side[1];
	v = 0.5 * (vl + vr);
	w = (vr - vl) / g_sim.track_true;
	g_sim.x  += v * cos(g_sim.th + 0.5 * w * dt) * dt;
	g_sim.y  += v * sin(g_sim.th + 0.5 * w * dt) * dt;
	g_sim.th += w * dt;
	while (g_sim.th >  M_PI) g_sim.th -= 2 * M_PI;
	while (g_sim.th <= -M_PI) g_sim.th += 2 * M_PI;

	/* encoders: cada lado tiene dos encoders con pequenas diferencias de patinaje */
	dist_per_tick = 2.0 * M_PI * g_sim.wheel_radius / g_sim.ticks_rev;
	g_sim.tick_acc[0] += ENCODER_SIGN_L1 * vl * dt / dist_per_tick * 1.01;  /* L1 */
	g_sim.tick_acc[1] += ENCODER_SIGN_L2 * vl * dt / dist_per_tick;         /* L2 */
	g_sim.tick_acc[2] += ENCODER_SIGN_R1 * vr * dt / dist_per_tick * 0.99;  /* R1 */
	g_sim.tick_acc[3] += ENCODER_SIGN_R2 * vr * dt / dist_per_tick;         /* R2 */
	g_sim.t += dt;
}

/* ------------------------------ API rover_hw.h ------------------------------------ */

void Hw_Init(void) { g_sim.pwm[0] = g_sim.pwm[1] = 0; }

void Hw_MotorsSet(int16_t pwm_left, int16_t pwm_right)
{
	if (pwm_left  >  255) pwm_left  =  255;
	if (pwm_left  < -255) pwm_left  = -255;
	if (pwm_right >  255) pwm_right =  255;
	if (pwm_right < -255) pwm_right = -255;
	g_sim.pwm[0] = pwm_left;
	g_sim.pwm[1] = pwm_right;
}

void Hw_MotorsStop(void) { g_sim.pwm[0] = g_sim.pwm[1] = 0; }

/* Toma la parte entera de los pulsos acumulados (como el contador del IP) */
static int8_t take_ticks(int i)
{
	double whole = trunc(g_sim.tick_acc[i]);
	g_sim.tick_acc[i] -= whole;
	if (whole > 127) whole = 127;       /* el IP real desbordaria; aqui se satura */
	if (whole < -128) whole = -128;
	return (int8_t)whole;
}

void Hw_EncodersRead(rover_encoders_raw_t *raw)
{
	int8_t now[4];
	int i;
	for (i = 0; i < 4; ++i) now[i] = take_ticks(i);
	if (g_sim.encoder_delay) {
		raw->l1 = g_sim.latched[0]; raw->l2 = g_sim.latched[1];
		raw->r1 = g_sim.latched[2]; raw->r2 = g_sim.latched[3];
		for (i = 0; i < 4; ++i) g_sim.latched[i] = now[i];
	} else {
		raw->l1 = now[0]; raw->l2 = now[1]; raw->r1 = now[2]; raw->r2 = now[3];
	}
}

void    Hw_LedsWrite(uint8_t value) { g_sim.leds = value; }
uint8_t Hw_SwitchesRead(void)       { return g_sim.switches; }
uint8_t Hw_KeyEventsGet(void)       { uint8_t k = g_sim.keys; g_sim.keys = 0; return k; }
