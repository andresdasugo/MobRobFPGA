/*
 * =====================================================================================
 *  ARCHIVO      : rover_pid.h
 *  DESCRIPCION  : Controlador PID discreto generico (proporcional-integral-derivativo).
 *
 *  Se usa en dos lugares:
 *    1. Controlador de pose PID: corrige el error de orientacion hacia el objetivo.
 *    2. Lazo de velocidad de cada oruga (modo PI, con Kd = 0).
 *
 *  ECUACIONES (tiempo discreto, periodo T):
 *     e[k]  = error (lo calcula quien llama; para angulos ya debe venir normalizado)
 *     P[k]  = Kp * e[k]
 *     I[k]  = I[k-1] + Ki * T * (e[k] + e[k-1]) / 2          (regla trapezoidal)
 *     D[k]  = (2*Kd*(e[k]-e[k-1]) + (2*tau - T)*D[k-1]) / (2*tau + T)
 *             (derivada con filtro paso bajo de constante tau, discretizada por Tustin)
 *     u[k]  = sat( P + I + D , [out_min, out_max] )
 *  ANTI-WINDUP: el integrador se recorta dinamicamente para que P + I nunca supere los
 *  limites de salida (evita que el integrador "se cargue" mientras el actuador esta
 *  saturado, lo que provocaria grandes sobrepicos).
 *
 *  CAMBIOS respecto a la version original:
 *    - El error se recibe ya calculado: para angulos el llamador usa wrap_angle(), y la
 *      derivada tambien se calcula sobre ese error, evitando el salto de 2*pi que producia
 *      la derivada sobre la medicion cuando el angulo cruzaba +-180 grados.
 *    - Las ganancias viven fuera de la estructura (en g_params) para poder cambiarlas
 *      en caliente; la estructura solo guarda la "memoria" del controlador.
 *    - Se elimino SimplePIDControl() (duplicaba funcionalidad, sin limites ni anti-windup).
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_PID_H_
#define ROVER_PID_H_

#include <stdbool.h>

/* Ganancias y limites (se pasan en cada llamada). */
typedef struct {
	float kp;        /* ganancia proporcional                         */
	float ki;        /* ganancia integral   [1/s]                      */
	float kd;        /* ganancia derivativa [s]                        */
	float tau;       /* constante del filtro del derivativo [s]        */
	float out_min;   /* salida minima                                  */
	float out_max;   /* salida maxima                                  */
} rover_pid_gains_t;

/* Memoria interna del PID (NO modificar desde fuera; usar PID_Reset). */
typedef struct {
	float integrator;
	float differentiator;
	float prev_error;
	bool  first;         /* true en la primera llamada tras un reset (no deriva) */
	/* Ultimas componentes, utiles para registrar y depurar */
	float p, i, d, out;
} rover_pid_t;

void  PID_Reset (rover_pid_t *pid);
float PID_Update(rover_pid_t *pid, const rover_pid_gains_t *g, float error, float dt);

#endif /* ROVER_PID_H_ */
