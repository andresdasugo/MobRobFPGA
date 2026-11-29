/*
 * =====================================================================================
 *  ARCHIVO      : rover_odometry.h
 *  DESCRIPCION  : Odometria: estima la pose (x, y, theta) del robot integrando los pulsos
 *                 de los encoders. Tambien calcula la velocidad medida de cada oruga.
 *
 *  MODELO (robot diferencial / oruga):
 *     metros por pulso         m = 2*pi*R / N
 *     avance oruga izquierda   dL = m * pulsosL
 *     avance oruga derecha     dR = m * pulsosR
 *     avance del centro        dC = (dL + dR) / 2
 *     giro del robot           dTheta = (dR - dL) / L_ef         (L_ef = separacion efectiva)
 *     integracion (punto medio, mas exacta que la de Euler usada originalmente):
 *        x     += dC * cos(theta + dTheta/2)
 *        y     += dC * sin(theta + dTheta/2)
 *        theta  = wrap(theta + dTheta)
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_ODOMETRY_H_
#define ROVER_ODOMETRY_H_

#include "rover_types.h"

typedef struct {
	rover_pose_t pose;        /* pose estimada                                   */
	float        path_m;      /* distancia total recorrida (siempre positiva)    */
	rover_lr_t   dist;        /* avance de cada oruga en el ultimo periodo [m]   */
	rover_lr_t   speed_raw;   /* velocidad instantanea de cada oruga [m/s]       */
	rover_lr_t   speed;       /* velocidad filtrada de cada oruga [m/s]          */
	int32_t      ticks_left;  /* pulsos acumulados lado izquierdo (diagnostico)  */
	int32_t      ticks_right; /* pulsos acumulados lado derecho                  */
} rover_odometry_t;

/* Pone la pose en 'start' y borra acumulados y velocidades. */
void Odometry_Reset(rover_odometry_t *od, const rover_pose_t *start);

/* Convierte los cuatro contadores en pulsos por lado, segun signos y fuente de
 * rover_config.h (ENCODER_SIGN_xx, ENCODER_SOURCE_xx). */
void Odometry_TicksPerSide(const rover_encoders_raw_t *raw, float *ticks_left, float *ticks_right);

/* Actualiza la odometria con los pulsos de un periodo de duracion dt [s]. */
void Odometry_Update(rover_odometry_t *od, const rover_encoders_raw_t *raw, float dt);

#endif /* ROVER_ODOMETRY_H_ */
