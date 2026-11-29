/*
 * =====================================================================================
 *  ARCHIVO      : rover_math.h
 *  DESCRIPCION  : Utilidades matematicas pequenas usadas por todos los controladores.
 *                 Funciones "static inline": el compilador las copia donde se usan, por lo
 *                 que no cuestan una llamada a funcion. Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_MATH_H_
#define ROVER_MATH_H_

#include <math.h>
#include <stdbool.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ROVER_PI        ((float)M_PI)
#define ROVER_TWO_PI    (2.0f * ROVER_PI)
#define DEG2RAD(d)      ((d) * (ROVER_PI / 180.0f))
#define RAD2DEG(r)      ((r) * (180.0f / ROVER_PI))

/* Limita x al intervalo [lo, hi]. */
static inline float clampf(float x, float lo, float hi)
{
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* Signo de x: -1, 0 o +1. */
static inline float signf(float x)
{
	return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
}

/* Funcion de saturacion usada en control por modos deslizantes:
 *   sat(s) = s   si |s| <= 1        sat(s) = signo(s)  si |s| > 1
 * Sustituye a signo(s) para eliminar el "chattering" (vibracion) dentro de la capa limite. */
static inline float satf(float s)
{
	return clampf(s, -1.0f, 1.0f);
}

/* Normaliza un angulo al intervalo (-pi, pi].
 * Ejemplo: 3*pi/2 -> -pi/2.  Es fundamental para que un error de +179 grados y uno de
 * -181 grados se traten como lo que son: casi el mismo angulo. */
static inline float wrap_angle(float a)
{
	while (a > ROVER_PI)   a -= ROVER_TWO_PI;
	while (a <= -ROVER_PI) a += ROVER_TWO_PI;
	return a;
}

/* Filtro paso bajo de primer orden (media movil exponencial):
 *   y[k] = y[k-1] + alpha * (x[k] - y[k-1])      0 < alpha <= 1
 * alpha = 1 -> sin filtro;  alpha pequeno -> mas suave pero con mas retardo. */
static inline float lpf(float y_prev, float x, float alpha)
{
	return y_prev + alpha * (x - y_prev);
}

/* Limitador de pendiente: el valor solo puede cambiar 'max_step' por llamada. */
static inline float rate_limit(float prev, float target, float max_step)
{
	float d = target - prev;
	if (d >  max_step) d =  max_step;
	if (d < -max_step) d = -max_step;
	return prev + d;
}

/* sin(x)/x con el limite correcto en x = 0 (vale 1). Se usa en la ley de Lyapunov. */
static inline float sincf(float x)
{
	return (fabsf(x) < 1.0e-4f) ? (1.0f - x * x / 6.0f) : (sinf(x) / x);
}

#endif /* ROVER_MATH_H_ */
