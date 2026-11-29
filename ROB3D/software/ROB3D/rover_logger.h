/*
 * =====================================================================================
 *  ARCHIVO      : rover_logger.h
 *  DESCRIPCION  : Registro de datos (data logging) de los experimentos.
 *
 *  TODO lo que el robot envia es TEXTO, una linea por mensaje, campos separados por comas
 *  (formato CSV) y con un prefijo que indica el tipo de registro:
 *
 *   $BOOT,version,robot_id                       arranque del firmware
 *   $EXP,id,ctrl,mode,wheel,period_ms,t0_ms,wp_count,version     inicio de experimento
 *   $WPT,id,i,x,y,theta,final                    cada punto de paso de la mision
 *   $PAR,id,nombre=valor,nombre=valor,...        TODOS los parametros (varias lineas)
 *   $HDR,TEL,k,t_ms,...                          nombres de columnas de $TEL
 *   $HDR,SEN,...  $HDR,SUM,...                   nombres de columnas de $SEN y $SUM
 *   $TEL,k,t_ms,stage,wp,x,y,th,...              una muestra del lazo de control
 *   $SEN,t_ms,us1..us8,...                       una muestra de los sensores lentos
 *   $EVT,t_ms,tipo,texto,valor                   eventos (waypoint, obstaculo, choque...)
 *   $SUM,id,ctrl,...                             indices de desempeno al terminar
 *   $DMP,...                                     igual que $TEL, durante una descarga DUMP
 *   $STA,...                                     estado periodico (1 Hz)
 *   $ACK / $ERR / $PRM / $INF                    respuestas a comandos
 *
 *  Gracias a $EXP, $PAR y $HDR cada archivo de datos es AUTODESCRIPTIVO: el script de PC
 *  sabe que controlador, que ganancias y que columnas tiene cada experimento.
 *
 *  Ademas cada muestra del lazo se guarda en un buffer en la SDRAM (LOG_RAM_SAMPLES) para
 *  poder descargarla completa (comando DUMP) aunque la radio pierda paquetes.
 *  Modulo PORTABLE (solo usa Comm_SendLine y Port_TimeMs).
 * =====================================================================================
 */
#ifndef ROVER_LOGGER_H_
#define ROVER_LOGGER_H_

#include "rover_types.h"
#include "rover_metrics.h"
#include "rover_mission.h"

/* Una muestra del lazo de control (80 bytes). */
typedef struct {
	uint32_t k;                 /* numero de muestra dentro del experimento             */
	uint32_t t_ms;              /* ms desde el inicio del experimento                   */
	uint8_t  stage;             /* etapa del controlador de pose (0,1,2)                */
	uint8_t  wp;                /* indice del waypoint activo                           */
	uint8_t  flags;             /* FLAG_xxx de rover_types.h                            */
	uint8_t  reserved;
	float    x, y, th;          /* pose estimada [m, m, rad]                            */
	float    xg, yg, thg;       /* objetivo activo                                      */
	float    rho, alpha, eth;   /* errores [m, rad, rad]                                */
	float    v, w;              /* comando del controlador de pose (tras limites)       */
	float    vl_ref, vr_ref;    /* referencias de velocidad de orugas [m/s]             */
	float    vl, vr;            /* velocidades medidas de orugas [m/s]                  */
	int16_t  pwm_l, pwm_r;      /* PWM aplicado (-255..255)                             */
	int8_t   e_l1, e_l2, e_r1, e_r2;   /* pulsos crudos de los 4 encoders en el periodo */
} log_sample_t;

/* Datos que identifican un experimento. */
typedef struct {
	uint16_t              exp_id;
	rover_controller_id_t ctrl;
	rover_mode_t          mode;
	rover_wheel_ctrl_id_t wheel;
	uint32_t              t0_ms;
} log_exp_meta_t;

void     Log_Init(void);
void     Log_Boot(void);

void     Log_ExperimentStart(const log_exp_meta_t *meta, const rover_mission_t *mission);
void     Log_Sample(const log_sample_t *s);
void     Log_ExperimentEnd(const log_exp_meta_t *meta, const rover_metrics_t *m, rover_end_reason_t reason);

void     Log_Sensors(const rover_sensors_t *s);
void     Log_Event(const char *type, const char *text, int32_t value);
void     Log_Params(uint16_t exp_id);
void     Log_Headers(void);

/* Descarga del registro en RAM (solo con el robot detenido). */
bool     Log_DumpBegin(void);
bool     Log_DumpStep(uint16_t max_lines);   /* true mientras queden lineas */
bool     Log_DumpActive(void);
uint32_t Log_RamCount(void);

const char *Log_ModeName(rover_mode_t m);
const char *Log_EndName(rover_end_reason_t r);

#endif /* ROVER_LOGGER_H_ */
