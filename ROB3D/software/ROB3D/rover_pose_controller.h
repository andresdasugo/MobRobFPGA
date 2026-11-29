/*
 * =====================================================================================
 *  ARCHIVO      : rover_pose_controller.h
 *  DESCRIPCION  : Controladores de POSE (alto nivel). Dado donde esta el robot (pose) y a
 *                 donde debe ir (objetivo), calculan las velocidades del cuerpo (v, w).
 *
 *  VARIABLES DE ERROR comunes a todos los controladores (figura en el manual):
 *      dx = x_obj - x,   dy = y_obj - y
 *      rho     = sqrt(dx^2 + dy^2)                distancia al objetivo
 *      phi     = atan2(dy, dx)                    direccion robot -> objetivo
 *      alpha   = wrap(phi - theta)                cuanto debe girar el robot para "mirar" al objetivo
 *      beta    = wrap(theta_obj - phi)            angulo entre la linea de llegada y la orientacion final
 *      e_theta = wrap(theta_obj - theta)          error de orientacion final
 *
 *  CONTROLADORES IMPLEMENTADOS (seleccion con CTRL <n> o con los switches SW[2:0]):
 *      0 PID      : PID sobre alfa + v proporcional a rho. Gira en el sitio si alfa es grande.
 *      1 LYAPUNOV : Aicardi et al. (1995). Estabilidad garantizada por una funcion de Lyapunov.
 *      2 POLAR    : ley lineal en coordenadas polares (Astolfi 1999 / Siegwart 2011).
 *      3 SMC      : control por modos deslizantes con capa limite (robusto a deslizamiento).
 *      4 FUZZY    : controlador difuso Takagi-Sugeno de orden 0 con 15 reglas.
 *
 *  ETAPAS (iguales para todos, para compararlos con las mismas reglas):
 *      APPROACH : se aplica la ley propia de cada controlador hasta entrar en el radio de llegada.
 *      FINAL    : (solo objetivos "finales") v = 0 y se gira en el sitio hasta |e_theta| < ang_tol
 *                 con una ley P comun:  w = signo(e) * max(final_kp*|e|, final_wmin).
 *      DONE     : objetivo cumplido.
 *  Los puntos intermedios de una mision (final = false) se dan por cumplidos al entrar en
 *  su radio, sin detenerse.
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_POSE_CONTROLLER_H_
#define ROVER_POSE_CONTROLLER_H_

#include "rover_types.h"
#include "rover_pid.h"

/* Objetivo de un controlador de pose. */
typedef struct {
	float x, y, theta;   /* pose objetivo [m, m, rad]                                   */
	bool  final;         /* true: detenerse y orientarse; false: punto de paso          */
	float radius;        /* radio de llegada [m]                                         */
} rover_goal_t;

/* Etapas */
#define POSE_STAGE_APPROACH  0u
#define POSE_STAGE_FINAL     1u
#define POSE_STAGE_DONE      2u

/* Errores calculados en cada periodo (se registran en la telemetria). */
typedef struct {
	float   rho;       /* [m]   */
	float   alpha;     /* [rad] */
	float   beta;      /* [rad] */
	float   e_theta;   /* [rad] */
	uint8_t stage;
} rover_pose_errors_t;

/* Estado interno de un controlador de pose. */
typedef struct {
	rover_controller_id_t id;
	uint8_t     stage;
	rover_pid_t heading_pid;     /* usado por el controlador PID                           */
	uint8_t     pid_mode;        /* PID: 0 = girando en el sitio, 1 = avanzando            */
	bool        dir_decided;     /* POLAR: sentido de marcha decidido para este objetivo  */
	float       dir;             /* POLAR: +1 adelante, -1 atras                           */
} rover_pose_ctrl_t;

/* Inicializa el controlador con el tipo 'id' y borra su memoria. */
void PoseCtrl_Init(rover_pose_ctrl_t *pc, rover_controller_id_t id);

/* Llamar cada vez que cambia el objetivo (nuevo waypoint): reinicia etapa y memoria. */
void PoseCtrl_NewGoal(rover_pose_ctrl_t *pc);

/* Calcula los errores geometricos entre la pose y el objetivo (sin modificar estado). */
void PoseCtrl_ComputeErrors(const rover_pose_t *pose, const rover_goal_t *goal, rover_pose_errors_t *err);

/* Ejecuta un periodo del controlador.
 *   pose  : pose actual (odometria)            goal : objetivo
 *   dt    : periodo [s]                        out  : velocidades calculadas (v, w)
 *   err   : errores y etapa (para registrar)
 * Devuelve true cuando el objetivo esta cumplido (etapa DONE). */
bool PoseCtrl_Run(rover_pose_ctrl_t *pc, const rover_pose_t *pose, const rover_goal_t *goal,
                  float dt, rover_velocities_t *out, rover_pose_errors_t *err);

/* Nombre corto del controlador ("PID", "LYAPUNOV", ...). */
const char *PoseCtrl_Name(rover_controller_id_t id);

/* Busca un controlador por nombre o numero ("PID", "lyap", "2"...). Devuelve CTRL_COUNT si no existe. */
rover_controller_id_t PoseCtrl_FromString(const char *s);

#endif /* ROVER_POSE_CONTROLLER_H_ */
