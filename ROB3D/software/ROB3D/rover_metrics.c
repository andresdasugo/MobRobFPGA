/*
 * =====================================================================================
 *  ARCHIVO      : rover_metrics.c
 *  DESCRIPCION  : Implementacion de los indices de desempeno. Modulo PORTABLE.
 * =====================================================================================
 */
#include <math.h>
#include <string.h>
#include "rover_metrics.h"
#include "rover_params.h"
#include "rover_pose_controller.h"

void Metrics_Reset(rover_metrics_t *m)
{
	memset(m, 0, sizeof(*m));
}

void Metrics_Update(rover_metrics_t *m, float dt, float rho, float alpha, float e_theta,
                    uint8_t stage, bool last_waypoint, float v, float w,
                    float pwm_l, float pwm_r, float path_m, float power_w)
{
	float half_track = 0.5f * g_params.track_eff;
	float wl;

	m->samples++;
	m->t_s += dt;

	m->iae  += fabsf(rho) * dt;
	m->ise  += rho * rho * dt;
	m->itae += m->t_s * fabsf(rho) * dt;
	if (stage == POSE_STAGE_APPROACH) {
		m->iae_alpha += fabsf(alpha) * dt;
	}

	wl = w * half_track;
	m->eff_v   += (v * v + wl * wl) * dt;
	m->eff_pwm += ((pwm_l * pwm_l + pwm_r * pwm_r) / (255.0f * 255.0f)) * dt;
	if (m->samples > 1u) {
		m->tv_w += fabsf(w - m->prev_w);
	}
	m->prev_w = w;

	if (fabsf(pwm_l) > m->max_pwm) m->max_pwm = fabsf(pwm_l);
	if (fabsf(pwm_r) > m->max_pwm) m->max_pwm = fabsf(pwm_r);

	m->path_m    = path_m;
	m->final_rho = rho;
	m->final_eth = e_theta;
	if (last_waypoint && !m->arrived && (stage != POSE_STAGE_APPROACH)) {
		m->arrived    = true;
		m->arrive_eth = e_theta;
	}
	m->energy_j += power_w * dt;
}
