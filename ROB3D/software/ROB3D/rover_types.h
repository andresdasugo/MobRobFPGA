/*
 * =====================================================================================
 *  ARCHIVO      : rover_types.h
 *  DESCRIPCION  : Tipos de datos compartidos por todos los modulos del firmware.
 *
 *  Reunir los tipos en un solo archivo evita dependencias circulares entre modulos y
 *  permite que el simulador de PC (sim/) use exactamente las mismas estructuras.
 *  Este archivo es PORTABLE: no incluye nada especifico del Nios II ni de FreeRTOS.
 * =====================================================================================
 */
#ifndef ROVER_TYPES_H_
#define ROVER_TYPES_H_

#include <stdint.h>
#include <stdbool.h>
#include "rover_config.h"

/* ---------------------------------- GEOMETRIA ------------------------------------- */

/* Pose (posicion + orientacion) del robot en el plano, en el marco del mundo.
 * El marco del mundo se fija al iniciar cada experimento: el robot arranca en (0,0,0)
 * mirando hacia +x.  theta se mide desde +x, positivo en sentido antihorario,
 * y siempre se mantiene en el intervalo (-pi, pi]. */
typedef struct {
	float x;        /* [m]   */
	float y;        /* [m]   */
	float theta;    /* [rad] */
} rover_pose_t;

/* Velocidades del cuerpo del robot (modelo uniciclo). */
typedef struct {
	float v;        /* velocidad lineal hacia adelante [m/s]          */
	float w;        /* velocidad angular, + = antihorario [rad/s]     */
} rover_velocities_t;

/* Par generico izquierda / derecha (velocidades de oruga, PWM, distancias...). */
typedef struct {
	float left;
	float right;
} rover_lr_t;

/* Pulsos de los cuatro encoders leidos en el ultimo periodo (con signo, sin corregir). */
typedef struct {
	int8_t l1;
	int8_t l2;
	int8_t r1;
	int8_t r2;
} rover_encoders_raw_t;

/* ----------------------------- SELECCIONES / MODOS -------------------------------- */

/* Controladores de pose (alto nivel). El numero es el que se usa en los switches,
 * en los comandos (CTRL n) y en los registros. */
typedef enum {
	CTRL_PID      = 0,   /* PID de orientacion + velocidad proporcional a la distancia  */
	CTRL_LYAPUNOV = 1,   /* ley de Aicardi et al. basada en una funcion de Lyapunov     */
	CTRL_POLAR    = 2,   /* ley lineal en coordenadas polares (Astolfi / Siegwart)      */
	CTRL_SMC      = 3,   /* control por modos deslizantes con capa limite               */
	CTRL_FUZZY    = 4,   /* control difuso Takagi-Sugeno                                */
	CTRL_COUNT
} rover_controller_id_t;

/* Controladores de bajo nivel (velocidad de cada oruga). */
typedef enum {
	WHEEL_CTRL_OPEN_LOOP = 0,   /* solo pre-alimentacion (curva PWM = f(v))      */
	WHEEL_CTRL_PI        = 1,   /* pre-alimentacion + PI con anti-windup         */
	WHEEL_CTRL_COUNT
} rover_wheel_ctrl_id_t;

/* Modos de experimento. */
typedef enum {
	MODE_GOAL      = 0,   /* ir a una pose objetivo (GOAL x y theta)            */
	MODE_SQUARE    = 1,   /* recorrer un cuadrado de lado square_side           */
	MODE_PATH      = 2,   /* recorrer una lista de puntos cargada por comandos  */
	MODE_IDENT     = 3,   /* identificacion: escalones de PWM en lazo abierto   */
	MODE_WHEELTEST = 4,   /* prueba del lazo de velocidad de las orugas         */
	MODE_MANUAL    = 5,   /* teleoperacion con comandos VW v w                  */
	MODE_COUNT
} rover_mode_t;

/* Estado del experimento (maquina de estados del lazo de control). */
typedef enum {
	EXP_IDLE     = 0,   /* motores apagados, esperando START                        */
	EXP_RUNNING  = 1,   /* experimento en curso                                     */
	EXP_FINISHED = 2,   /* termino (llego, tiempo agotado o abortado); vuelve a IDLE */
} rover_exp_state_t;

/* Motivo de finalizacion de un experimento. */
typedef enum {
	END_NONE    = 0,
	END_REACHED = 1,   /* llego al objetivo / completo la mision o la prueba */
	END_TIMEOUT = 2,   /* se agoto exp_timeout                               */
	END_ABORTED = 3,   /* STOP, boton KEY0 o parada de emergencia            */
} rover_end_reason_t;

/* Banderas (bits) que se registran en cada muestra del lazo de control. */
#define FLAG_SAFETY_FRONT   0x01u   /* avance bloqueado por obstaculo delante  */
#define FLAG_SAFETY_REAR    0x02u   /* retroceso bloqueado por obstaculo atras */
#define FLAG_SAT_V          0x04u   /* v saturada por v_max o aceleracion      */
#define FLAG_SAT_W          0x08u   /* w saturada por w_max o aceleracion      */
#define FLAG_SAT_PWM        0x10u   /* algun PWM llego a +-255                 */
#define FLAG_FINAL_STAGE    0x20u   /* en etapa de orientacion final           */
#define FLAG_BUMP           0x40u   /* el acelerometro detecto un golpe        */

/* ------------------------------------ SENSORES ------------------------------------ */

/* Datos del GPS (ultima sentencia NMEA valida). */
typedef struct {
	uint8_t  fix;          /* 0 = sin posicion, 1 = GPS, 2 = DGPS (campo de GGA)   */
	uint8_t  satellites;   /* satelites usados                                     */
	float    hdop;         /* dilucion horizontal de la precision                  */
	double   lat_deg;      /* latitud  [grados], + = norte                         */
	double   lon_deg;      /* longitud [grados], + = este                          */
	float    alt_m;        /* altitud sobre el nivel del mar [m]                   */
	float    speed_mps;    /* velocidad sobre el suelo (RMC) [m/s]                 */
	float    course_deg;   /* rumbo sobre el suelo (RMC) [grados]                  */
	uint32_t utc_hhmmss;   /* hora UTC como entero hhmmss                          */
	uint32_t sentences;    /* sentencias validas recibidas (diagnostico)           */
	uint32_t last_ms;      /* instante de la ultima sentencia valida               */
} rover_gps_t;

/* "Foto" de todos los sensores lentos, actualizada por la tarea de sensado.
 * Los demas modulos obtienen una COPIA con Sensing_GetSnapshot(). */
typedef struct {
	uint32_t t_ms;                              /* instante de la foto                     */

	/* Ultrasonidos */
	uint16_t us_mm[ULTRASONIC_COUNT];           /* ultima distancia [mm]                   */
	uint32_t us_last_ms[ULTRASONIC_COUNT];      /* instante de la ultima lectura           */
	uint8_t  us_valid_mask;                     /* bit i = lectura i reciente y en rango   */
	uint32_t us_frames;                         /* tramas validas totales (diagnostico)    */

	/* Acelerometro (en g, ya filtrado) y angulos de inclinacion */
	bool     accel_ok;
	float    ax_g, ay_g, az_g;
	float    pitch_rad, roll_rad;
	bool     bump;                              /* golpe detectado en los ultimos 200 ms   */

	/* ADC */
	bool     adc_ok;
	uint16_t adc_raw[ADC_CHANNELS];             /* cuentas 0..4095                         */
	float    vbat_v;                            /* tension de bateria calculada [V]        */
	float    i_left_a, i_right_a;               /* corrientes de motor calculadas [A]      */

	/* GPS */
	rover_gps_t gps;
} rover_sensors_t;

#endif /* ROVER_TYPES_H_ */
