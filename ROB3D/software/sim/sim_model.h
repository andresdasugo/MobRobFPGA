/*
 * =====================================================================================
 *  ARCHIVO      : sim_model.h
 *  DESCRIPCION  : Modelo fisico del robot usado por el simulador de PC.
 *
 *  El simulador compila EXACTAMENTE los mismos archivos portables del firmware
 *  (rover_control.c, controladores, odometria, registro, comandos...) y reemplaza solo la
 *  capa de hardware (rover_hw.h, rover_port.h, rover_comm.h, rover_sensing.h) por este
 *  modelo. Los parametros "verdaderos" del modelo son DISTINTOS a los nominales del
 *  firmware (como en la realidad), para evaluar la robustez de cada controlador.
 * =====================================================================================
 */
#ifndef SIM_MODEL_H_
#define SIM_MODEL_H_

#include <stdint.h>
#include "rover_types.h"

typedef struct {
	/* parametros verdaderos */
	double wheel_radius;      /* [m] */
	double ticks_rev;         /* pulsos por vuelta */
	double track_true;        /* separacion efectiva real (patinaje) [m] */
	double tau;               /* constante de tiempo de los motores [s] */
	double pwm_deadzone;      /* PWM minimo que mueve la oruga */
	double ff_off[2];         /* curva estatica PWM = off + gain*v, [0]=izq, [1]=der */
	double ff_gain[2];
	double speed_noise;       /* ruido de velocidad [m/s] */
	int    encoder_delay;     /* 1 = el IP devuelve la lectura del periodo anterior */
	/* estado verdadero */
	double x, y, th;          /* pose real */
	double v_side[2];         /* velocidad real de cada oruga */
	double tick_acc[4];       /* pulsos acumulados (fraccionarios) L1,L2,R1,R2 */
	int8_t latched[4];        /* registro de salida del IP */
	int16_t pwm[2];           /* PWM aplicado */
	uint8_t leds, switches, keys;
	double  t;                /* tiempo simulado [s] */
} sim_robot_t;

extern sim_robot_t g_sim;

void Sim_ModelInit(void);
void Sim_ModelStep(double dt);   /* integra la fisica dt segundos */
void Sim_ResetTruePose(void);

#endif
