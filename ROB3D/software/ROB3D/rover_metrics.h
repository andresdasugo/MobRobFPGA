/*
 * =====================================================================================
 *  ARCHIVO      : rover_metrics.h
 *  DESCRIPCION  : Indices de desempeno calculados A BORDO durante cada experimento, para
 *                 comparar controladores de forma objetiva. Al terminar se envian en una
 *                 linea $SUM (y el script de PC los recalcula a partir de $TEL para verificar).
 *
 *  DEFINICIONES (integrales aproximadas por sumas de rectangulos, dt = periodo de control):
 *    IAE   = integral |rho| dt              error absoluto integrado (precision global)
 *    ISE   = integral rho^2 dt              castiga mas los errores grandes
 *    ITAE  = integral t*|rho| dt            castiga los errores que persisten en el tiempo
 *    IAEA  = integral |alfa| dt             error de rumbo integrado (solo etapa APPROACH)
 *    EFFV  = integral (v^2 + (w*L/2)^2) dt  esfuerzo de control a nivel de cinematica
 *    EFFP  = integral (pwmL^2+pwmR^2)/255^2 dt   esfuerzo de control a nivel de actuador
 *    TVW   = suma |w[k] - w[k-1]|           variacion total de w (suavidad, "nerviosismo")
 *    path  = distancia recorrida [m]        t_end = duracion [s]
 *    final_rho, final_eth = error de posicion y orientacion al terminar
 *    arrive_eth = error de orientacion en el instante de entrar al radio final (mide cuanto
 *                 del trabajo de orientacion hizo la ley propia del controlador)
 *    energy = integral Vbat*(iL+iR) dt [J]  (solo si cur_mon = 1)
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_METRICS_H_
#define ROVER_METRICS_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	uint32_t samples;
	float t_s;
	float iae, ise, itae, iae_alpha;
	float eff_v, eff_pwm, tv_w;
	float path_m;
	float final_rho, final_eth, arrive_eth;
	bool  arrived;          /* ya entro al radio final (arrive_eth valido) */
	float energy_j;
	float max_pwm;
	float prev_w;
	uint32_t safety_events;
} rover_metrics_t;

void Metrics_Reset(rover_metrics_t *m);

/* Llamar una vez por periodo mientras el experimento esta en marcha. */
void Metrics_Update(rover_metrics_t *m, float dt, float rho, float alpha, float e_theta,
                    uint8_t stage, bool last_waypoint, float v, float w,
                    float pwm_l, float pwm_r, float path_m, float power_w);

#endif /* ROVER_METRICS_H_ */
