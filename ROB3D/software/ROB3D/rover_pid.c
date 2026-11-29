/*
 * =====================================================================================
 *  ARCHIVO      : rover_pid.c
 *  DESCRIPCION  : Implementacion del PID discreto (ver ecuaciones en rover_pid.h).
 *                 Modulo PORTABLE.
 * =====================================================================================
 */
#include "rover_pid.h"

/* Borra la memoria del controlador. Llamar al iniciar un experimento o al cambiar
 * de etapa, para que el integrador no arrastre errores de una situacion anterior. */
void PID_Reset(rover_pid_t *pid)
{
	pid->integrator     = 0.0f;
	pid->differentiator = 0.0f;
	pid->prev_error     = 0.0f;
	pid->first          = true;
	pid->p = pid->i = pid->d = pid->out = 0.0f;
}

float PID_Update(rover_pid_t *pid, const rover_pid_gains_t *g, float error, float dt)
{
	float proportional, lim_max_int, lim_min_int, out;

	if (dt <= 0.0f) {
		return pid->out;   /* proteccion: periodo invalido, se repite la ultima salida */
	}
	if (pid->first) {
		/* sin historia: se toma el error actual como anterior para no generar un pico */
		pid->prev_error = error;
		pid->first      = false;
	}

	/* ---- Parte proporcional ---- */
	proportional = g->kp * error;

	/* ---- Parte integral (trapezoidal) ---- */
	pid->integrator += 0.5f * g->ki * dt * (error + pid->prev_error);

	/* ---- Anti-windup: limites dinamicos del integrador ---- */
	lim_max_int = (g->out_max > proportional) ? (g->out_max - proportional) : 0.0f;
	lim_min_int = (g->out_min < proportional) ? (g->out_min - proportional) : 0.0f;
	if (pid->integrator > lim_max_int) pid->integrator = lim_max_int;
	if (pid->integrator < lim_min_int) pid->integrator = lim_min_int;

	/* ---- Parte derivativa filtrada (Tustin). Con tau = 0 y T > 0 se reduce a
	 *      D = 2*Kd*(e - e_prev)/T - D_prev, por eso se recomienda tau >= T. ---- */
	pid->differentiator = (2.0f * g->kd * (error - pid->prev_error)
	                    + (2.0f * g->tau - dt) * pid->differentiator)
	                    / (2.0f * g->tau + dt);

	/* ---- Salida saturada ---- */
	out = proportional + pid->integrator + pid->differentiator;
	if (out > g->out_max) out = g->out_max;
	if (out < g->out_min) out = g->out_min;

	/* ---- Guardar memoria ---- */
	pid->prev_error = error;
	pid->p   = proportional;
	pid->i   = pid->integrator;
	pid->d   = pid->differentiator;
	pid->out = out;
	return out;
}
