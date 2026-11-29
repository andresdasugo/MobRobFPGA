/*
 * =====================================================================================
 *  ARCHIVO      : rover_params.h
 *  DESCRIPCION  : Parametros ajustables en tiempo de ejecucion.
 *
 *  Todos los parametros viven en UNA estructura global, g_params. Al arrancar se cargan
 *  los valores DEFAULT_* de rover_config.h (Params_LoadDefaults). Despues se pueden leer
 *  y modificar por radio con los comandos:
 *        GET <nombre>          -> responde  $PRM,<nombre>,<valor>
 *        SET <nombre> <valor>  -> cambia el valor (respetando minimo y maximo)
 *        PARAMS                -> lista todos los parametros
 *  Ademas, al inicio de cada experimento se registran TODOS los parametros en lineas $PAR,
 *  de modo que cada archivo de datos queda autodocumentado (se sabe con que ganancias
 *  se obtuvo).
 *
 *  Todos los campos son float para simplificar la tabla; los "booleanos" valen 0 o 1.
 *  Escribir un float de 32 bits alineado es una operacion atomica en el Nios II, por eso
 *  el supervisor puede cambiar un parametro mientras la tarea de control lo esta usando.
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_PARAMS_H_
#define ROVER_PARAMS_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	/* --- Robot --- */
	float wheel_radius;    /* radio de rueda [m]                                  */
	float ticks_rev;       /* pulsos por vuelta (x4)                              */
	float track_eff;       /* separacion efectiva de orugas [m]                   */

	/* --- Limites comunes --- */
	float v_max, w_max;    /* [m/s], [rad/s]                                      */
	float acc_v, acc_w;    /* [m/s^2], [rad/s^2]                                  */

	/* --- Objetivo y experimento --- */
	float goal_x, goal_y, goal_th_deg;
	float goal_r, wp_r, ang_tol;
	float final_kp, final_wmin;
	float square_side, exp_timeout;

	/* --- Controlador PID --- */
	float pid_kp, pid_ki, pid_kd, pid_tau, pid_kv, pid_turn;
	/* --- Controlador Lyapunov --- */
	float ly_gamma, ly_k, ly_h;
	/* --- Controlador polar --- */
	float po_krho, po_kalpha, po_kbeta, po_reverse;
	/* --- Controlador por modos deslizantes --- */
	float smc_eta_w, smc_k_w, smc_phi_w, smc_eta_v, smc_k_v, smc_phi_v, smc_rho_min;
	/* --- Controlador difuso --- */
	float fz_rho_mid, fz_rho_far, fz_alpha_s, fz_alpha_b;

	/* --- Lazo de velocidad de orugas --- */
	float wh_kp, wh_ki, wh_ff_gain, wh_ff_off, wh_vmax, wh_vmin, wh_lpf, wh_slew, wh_tref;

	/* --- Seguridad --- */
	float safe_on, safe_mm, safe_fmask, safe_rmask, bump_g, man_timeout;

	/* --- Bateria / corriente --- */
	float vbat_mon, vbat_low, cur_mon;

	/* --- Telemetria --- */
	float tel_div, sen_div, tel_fmt;

	/* --- Modos de prueba --- */
	float id_step_s, id_pwm_max, wt_step_s, wt_vmax;
} rover_params_t;

/* Descriptor de un parametro dentro de la tabla. */
typedef struct {
	const char *name;      /* nombre usado en SET/GET (minusculas)    */
	float      *value;     /* direccion del campo dentro de g_params   */
	float       min, max;  /* rango permitido                          */
	const char *help;      /* descripcion corta (comando HELP <param>) */
} rover_param_desc_t;

extern rover_params_t g_params;

void                       Params_LoadDefaults(void);
uint16_t                   Params_Count(void);
const rover_param_desc_t * Params_GetByIndex(uint16_t idx);
const rover_param_desc_t * Params_Find(const char *name);
/* Devuelve true si se cambio; false si el nombre no existe. El valor se recorta al rango. */
bool                       Params_Set(const char *name, float value, float *applied);

#endif /* ROVER_PARAMS_H_ */
