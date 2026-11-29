/*
 * =====================================================================================
 *  ARCHIVO      : rover_control.h
 *  DESCRIPCION  : Lazo de control principal y maquina de estados de los experimentos.
 *
 *  Control_Step() se ejecuta cada CONTROL_PERIOD_MS (50 ms) desde la tarea T_ctrl, que
 *  tiene la prioridad mas alta. En cada periodo:
 *     1. Lee los encoders y actualiza la odometria (siempre, incluso detenido).
 *     2. Toma una copia de los sensores (ultrasonidos, acelerometro, ADC, GPS).
 *     3. Atiende las peticiones del supervisor (START, STOP, reiniciar odometria...).
 *     4. Si hay un experimento en marcha:
 *          a. calcula (v, w) con el controlador de pose o el modo de prueba elegido,
 *          b. aplica los limites comunes de velocidad y aceleracion,
 *          c. aplica la capa de seguridad (obstaculos por ultrasonido),
 *          d. cinematica inversa -> velocidades de oruga -> controlador de rueda -> PWM,
 *          e. actualiza los indices de desempeno y registra la muestra.
 *     5. Escribe los PWM en el puente H y publica el estado.
 *
 *  Las funciones Control_RequestXxx y Control_SetXxx las llama OTRA tarea (supervisor): solo dejan
 *  la peticion anotada (protegida con una seccion critica) y Control_Step la ejecuta en su
 *  siguiente periodo. Asi la tarea de control es la unica que toca los motores.
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_CONTROL_H_
#define ROVER_CONTROL_H_

#include "rover_types.h"
#include "rover_metrics.h"

typedef struct {
	rover_exp_state_t     state;
	uint16_t              exp_id;          /* numero del ultimo experimento iniciado */
	rover_controller_id_t ctrl;            /* configuracion para el PROXIMO START    */
	rover_mode_t          mode;
	rover_wheel_ctrl_id_t wheel;
	rover_end_reason_t    last_end;        /* como termino el ultimo experimento     */
	rover_pose_t          pose;            /* pose actual                            */
	rover_lr_t            speed;           /* velocidad medida de cada oruga [m/s]   */
	int32_t               ticks_left, ticks_right;
	uint8_t               wp_index, wp_count;
	uint8_t               flags;           /* FLAG_xxx de la ultima muestra          */
	float                 t_exp_s;         /* tiempo transcurrido del experimento    */
	uint8_t               path_count;      /* puntos cargados para MODE_PATH         */
	bool                  motor_test;      /* prueba de motores en curso             */
	rover_metrics_t       last_metrics;    /* indices del ultimo experimento         */
} rover_control_status_t;

void Control_Init(void);
void Control_Step(void);

/* ---- Peticiones (seguras desde otra tarea) ---- */
bool Control_RequestStart(void);                 /* false si ya hay un experimento en curso */
void Control_RequestStop(void);
void Control_RequestResetOdometry(void);
bool Control_SetController(rover_controller_id_t id);   /* false si esta en marcha */
bool Control_SetMode(rover_mode_t mode);
bool Control_SetWheelCtrl(rover_wheel_ctrl_id_t id);
bool Control_PathClear(void);
bool Control_PathAdd(float x, float y, float theta_rad);
void Control_ManualCommand(float v, float w);
/* Prueba de actuadores con el robot detenido: aplica PWM fijos durante 'ms'. */
bool Control_RequestMotorTest(int16_t pwm_left, int16_t pwm_right, uint32_t ms);

void Control_GetStatus(rover_control_status_t *st);

#endif /* ROVER_CONTROL_H_ */
