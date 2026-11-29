/*
 * =====================================================================================
 *  ARCHIVO      : rover_odometry.c
 *  DESCRIPCION  : Implementacion de la odometria (ver rover_odometry.h). Modulo PORTABLE.
 *
 *  CAMBIOS respecto a UpdateOdometry() original:
 *    - Velocidades en m/s calculadas con el periodo real (antes: "10 * Dr" fijo para 100 ms,
 *      y en mm/s mientras la referencia estaba en rad/s -> el PID comparaba unidades distintas).
 *    - La correccion empirica theta = 0.5107*theta + 0.0735 se sustituyo por la separacion
 *      efectiva de orugas (track_eff), que es fisicamente equivalente y no introduce el
 *      desfase constante de 0.0735 rad (4.2 grados) en la orientacion inicial.
 *    - Integracion de punto medio y uso opcional de los cuatro encoders.
 * =====================================================================================
 */
#include <math.h>
#include "rover_odometry.h"
#include "rover_params.h"
#include "rover_math.h"

void Odometry_Reset(rover_odometry_t *od, const rover_pose_t *start)
{
	od->pose        = *start;
	od->pose.theta  = wrap_angle(start->theta);
	od->path_m      = 0.0f;
	od->dist.left   = od->dist.right  = 0.0f;
	od->speed_raw.left = od->speed_raw.right = 0.0f;
	od->speed.left  = od->speed.right = 0.0f;
	od->ticks_left  = od->ticks_right = 0;
}

/* Selecciona el/los encoders de un lado y aplica el signo de montaje. */
static float side_ticks(int8_t e1, int8_t e2, int sign1, int sign2, int source)
{
	float t1 = (float)(sign1 * (int)e1);
	float t2 = (float)(sign2 * (int)e2);
	switch (source) {
	case ENC_SRC_1:   return t1;
	case ENC_SRC_2:   return t2;
	case ENC_SRC_AVG: return 0.5f * (t1 + t2);
	default:          return t2;
	}
}

void Odometry_TicksPerSide(const rover_encoders_raw_t *raw, float *ticks_left, float *ticks_right)
{
	*ticks_left  = side_ticks(raw->l1, raw->l2, ENCODER_SIGN_L1, ENCODER_SIGN_L2, ENCODER_SOURCE_LEFT);
	*ticks_right = side_ticks(raw->r1, raw->r2, ENCODER_SIGN_R1, ENCODER_SIGN_R2, ENCODER_SOURCE_RIGHT);
}

void Odometry_Update(rover_odometry_t *od, const rover_encoders_raw_t *raw, float dt)
{
	float tl, tr, m_per_tick, d_c, d_th, th_mid;

	Odometry_TicksPerSide(raw, &tl, &tr);
	od->ticks_left  += (int32_t)lroundf(tl);
	od->ticks_right += (int32_t)lroundf(tr);

	/* metros por pulso: perimetro de la rueda / pulsos por vuelta */
	m_per_tick = (2.0f * ROVER_PI * g_params.wheel_radius) / g_params.ticks_rev;

	od->dist.left  = m_per_tick * tl;
	od->dist.right = m_per_tick * tr;

	/* velocidad de cada oruga = distancia / tiempo, mas filtro paso bajo */
	if (dt > 0.0f) {
		od->speed_raw.left  = od->dist.left  / dt;
		od->speed_raw.right = od->dist.right / dt;
		od->speed.left  = lpf(od->speed.left,  od->speed_raw.left,  g_params.wh_lpf);
		od->speed.right = lpf(od->speed.right, od->speed_raw.right, g_params.wh_lpf);
	}

	/* cinematica directa del robot diferencial */
	d_c  = 0.5f * (od->dist.left + od->dist.right);
	d_th = (od->dist.right - od->dist.left) / g_params.track_eff;

	th_mid = od->pose.theta + 0.5f * d_th;
	od->pose.x     += d_c * cosf(th_mid);
	od->pose.y     += d_c * sinf(th_mid);
	od->pose.theta  = wrap_angle(od->pose.theta + d_th);
	od->path_m     += fabsf(d_c);
}
