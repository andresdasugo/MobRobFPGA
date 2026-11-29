/*
 * =====================================================================================
 *  ARCHIVO      : rover_params.c
 *  DESCRIPCION  : Tabla de parametros ajustables (ver rover_params.h). Modulo PORTABLE.
 *
 *  COMO AGREGAR UN PARAMETRO NUEVO:
 *    1. Agregar el campo float en rover_params_t (rover_params.h).
 *    2. Agregar su valor por defecto DEFAULT_xxx en rover_config.h.
 *    3. Asignarlo en Params_LoadDefaults() y agregar una fila a kTable (abajo).
 *    Listo: ya se puede leer/escribir por radio y se registra en cada experimento.
 * =====================================================================================
 */
#include <string.h>
#include <ctype.h>
#include "rover_params.h"
#include "rover_config.h"

rover_params_t g_params;

/* Macro para no repetir "&g_params." en cada fila */
#define P(field) (&g_params.field)

/* Tabla: nombre, direccion, minimo, maximo, ayuda */
static const rover_param_desc_t kTable[] = {
	/* Robot */
	{ "wheel_r",     P(wheel_radius), 0.005f, 0.5f,   "radio de rueda [m]" },
	{ "ticks_rev",   P(ticks_rev),    1.0f,   100000, "pulsos de encoder por vuelta (x4)" },
	{ "track_eff",   P(track_eff),    0.05f,  2.0f,   "separacion efectiva de orugas [m]" },
	/* Limites */
	{ "v_max",       P(v_max),        0.0f,   2.0f,   "velocidad lineal maxima [m/s]" },
	{ "w_max",       P(w_max),        0.0f,   10.0f,  "velocidad angular maxima [rad/s]" },
	{ "acc_v",       P(acc_v),        0.01f,  20.0f,  "aceleracion lineal maxima [m/s2]" },
	{ "acc_w",       P(acc_w),        0.01f,  100.0f, "aceleracion angular maxima [rad/s2]" },
	/* Objetivo */
	{ "goal_x",      P(goal_x),       -100,   100,    "objetivo x [m]" },
	{ "goal_y",      P(goal_y),       -100,   100,    "objetivo y [m]" },
	{ "goal_th",     P(goal_th_deg),  -360,   360,    "objetivo theta [grados]" },
	{ "goal_r",      P(goal_r),       0.005f, 1.0f,   "radio de llegada final [m]" },
	{ "wp_r",        P(wp_r),         0.01f,  2.0f,   "radio de paso por waypoint [m]" },
	{ "ang_tol",     P(ang_tol),      0.005f, 1.0f,   "tolerancia de orientacion [rad]" },
	{ "final_kp",    P(final_kp),     0.0f,   20.0f,  "ganancia orientacion final [1/s]" },
	{ "final_wmin",  P(final_wmin),   0.0f,   5.0f,   "w minima orientacion final [rad/s]" },
	{ "square",      P(square_side),  0.1f,   20.0f,  "lado del cuadrado [m]" },
	{ "timeout",     P(exp_timeout),  1.0f,   3600,   "duracion maxima experimento [s]" },
	/* PID */
	{ "pid_kp",      P(pid_kp),       0.0f,   50.0f,  "PID: ganancia proporcional" },
	{ "pid_ki",      P(pid_ki),       0.0f,   50.0f,  "PID: ganancia integral" },
	{ "pid_kd",      P(pid_kd),       0.0f,   50.0f,  "PID: ganancia derivativa" },
	{ "pid_tau",     P(pid_tau),      0.0f,   5.0f,   "PID: filtro del derivativo [s]" },
	{ "pid_kv",      P(pid_kv),       0.0f,   10.0f,  "PID: v = kv*distancia [1/s]" },
	{ "pid_turn",    P(pid_turn),     0.0f,   3.2f,   "PID: giro en el sitio si |alfa|> [rad]" },
	/* Lyapunov */
	{ "ly_gamma",    P(ly_gamma),     0.0f,   20.0f,  "Lyapunov: gamma" },
	{ "ly_k",        P(ly_k),         0.0f,   50.0f,  "Lyapunov: k" },
	{ "ly_h",        P(ly_h),         0.0f,   50.0f,  "Lyapunov: h" },
	/* Polar */
	{ "po_krho",     P(po_krho),      0.0f,   20.0f,  "Polar: k_rho" },
	{ "po_kalpha",   P(po_kalpha),    0.0f,   50.0f,  "Polar: k_alpha" },
	{ "po_kbeta",    P(po_kbeta),     -50.0f, 0.0f,   "Polar: k_beta (negativa)" },
	{ "po_reverse",  P(po_reverse),   0.0f,   1.0f,   "Polar: 1 = permite marcha atras" },
	/* SMC */
	{ "smc_eta_w",   P(smc_eta_w),    0.0f,   10.0f,  "SMC: ganancia conmutacion angular" },
	{ "smc_k_w",     P(smc_k_w),      0.0f,   50.0f,  "SMC: ganancia proporcional angular" },
	{ "smc_phi_w",   P(smc_phi_w),    0.001f, 3.0f,   "SMC: capa limite angular [rad]" },
	{ "smc_eta_v",   P(smc_eta_v),    0.0f,   2.0f,   "SMC: ganancia conmutacion lineal" },
	{ "smc_k_v",     P(smc_k_v),      0.0f,   20.0f,  "SMC: ganancia proporcional lineal" },
	{ "smc_phi_v",   P(smc_phi_v),    0.001f, 2.0f,   "SMC: capa limite lineal [m]" },
	{ "smc_rho_min", P(smc_rho_min),  0.01f,  2.0f,   "SMC: distancia minima termino equiv. [m]" },
	/* Difuso */
	{ "fz_rho_mid",  P(fz_rho_mid),   0.01f,  10.0f,  "Difuso: distancia media [m]" },
	{ "fz_rho_far",  P(fz_rho_far),   0.02f,  20.0f,  "Difuso: distancia lejana [m]" },
	{ "fz_alpha_s",  P(fz_alpha_s),   0.01f,  3.0f,   "Difuso: angulo pequeno [rad]" },
	{ "fz_alpha_b",  P(fz_alpha_b),   0.02f,  3.14f,  "Difuso: angulo grande [rad]" },
	/* Ruedas */
	{ "wh_kp",       P(wh_kp),        0.0f,   10000,  "rueda: Kp [PWM/(m/s)]" },
	{ "wh_ki",       P(wh_ki),        0.0f,   100000, "rueda: Ki [PWM/(m)]" },
	{ "wh_ff_gain",  P(wh_ff_gain),   0.0f,   10000,  "rueda: feedforward [PWM/(m/s)]" },
	{ "wh_ff_off",   P(wh_ff_off),    0.0f,   255,    "rueda: PWM minimo (zona muerta)" },
	{ "wh_vmax",     P(wh_vmax),      0.01f,  5.0f,   "rueda: velocidad maxima de oruga [m/s]" },
	{ "wh_vmin",     P(wh_vmin),      0.0f,   0.5f,   "rueda: referencia minima [m/s]" },
	{ "wh_lpf",      P(wh_lpf),       0.01f,  1.0f,   "rueda: filtro velocidad medida (0-1]" },
	{ "wh_slew",     P(wh_slew),      1.0f,   255,    "rueda: cambio maximo de PWM por periodo" },
	{ "wh_tref",     P(wh_tref),      0.0f,   2.0f,   "rueda: constante del modelo de referencia [s]" },
	/* Seguridad */
	{ "safe_on",     P(safe_on),      0.0f,   1.0f,   "1 = parada por obstaculo activa" },
	{ "safe_mm",     P(safe_mm),      0.0f,   5000,   "distancia de parada [mm]" },
	{ "safe_fmask",  P(safe_fmask),   0.0f,   255,    "mascara sensores frontales" },
	{ "safe_rmask",  P(safe_rmask),   0.0f,   255,    "mascara sensores traseros" },
	{ "bump_g",      P(bump_g),       0.05f,  16.0f,  "umbral de choque [g]" },
	{ "man_timeout", P(man_timeout),  50.0f,  10000,  "MANUAL: parada sin comandos [ms]" },
	/* Bateria */
	{ "vbat_mon",    P(vbat_mon),     0.0f,   1.0f,   "1 = vigilar bateria (ADC)" },
	{ "vbat_low",    P(vbat_low),     0.0f,   60.0f,  "umbral de bateria baja [V]" },
	{ "cur_mon",     P(cur_mon),      0.0f,   1.0f,   "1 = medir corriente/energia (ADC)" },
	/* Telemetria */
	{ "tel_div",     P(tel_div),      1.0f,   1000,   "$TEL cada N periodos de control" },
	{ "sen_div",     P(sen_div),      0.0f,   1000,   "$SEN cada N periodos supervisor (0=off)" },
	{ "tel_fmt",     P(tel_fmt),      0.0f,   1.0f,   "0 = CSV, 1 = JSON heredado" },
	/* Pruebas */
	{ "id_step_s",   P(id_step_s),    0.2f,   30.0f,  "IDENT: duracion escalon [s]" },
	{ "id_pwm_max",  P(id_pwm_max),   10.0f,  255,    "IDENT: PWM maximo" },
	{ "wt_step_s",   P(wt_step_s),    0.2f,   30.0f,  "WHEEL: duracion escalon [s]" },
	{ "wt_vmax",     P(wt_vmax),      0.01f,  2.0f,   "WHEEL: velocidad maxima [m/s]" },
};

#define PARAM_COUNT ((uint16_t)(sizeof(kTable) / sizeof(kTable[0])))

void Params_LoadDefaults(void)
{
	g_params.wheel_radius = DEFAULT_WHEEL_RADIUS_M;
	g_params.ticks_rev    = DEFAULT_TICKS_PER_REV;
	g_params.track_eff    = DEFAULT_TRACK_EFFECTIVE_M;

	g_params.v_max = DEFAULT_V_MAX;   g_params.w_max = DEFAULT_W_MAX;
	g_params.acc_v = DEFAULT_ACC_V;   g_params.acc_w = DEFAULT_ACC_W;

	g_params.goal_x      = DEFAULT_GOAL_X;
	g_params.goal_y      = DEFAULT_GOAL_Y;
	g_params.goal_th_deg = DEFAULT_GOAL_TH_DEG;
	g_params.goal_r      = DEFAULT_GOAL_RADIUS;
	g_params.wp_r        = DEFAULT_WP_RADIUS;
	g_params.ang_tol     = DEFAULT_ANGLE_TOL;
	g_params.final_kp    = DEFAULT_FINAL_KP;
	g_params.final_wmin  = DEFAULT_FINAL_WMIN;
	g_params.square_side = DEFAULT_SQUARE_SIDE;
	g_params.exp_timeout = DEFAULT_EXP_TIMEOUT_S;

	g_params.pid_kp  = DEFAULT_PID_KP;   g_params.pid_ki   = DEFAULT_PID_KI;
	g_params.pid_kd  = DEFAULT_PID_KD;   g_params.pid_tau  = DEFAULT_PID_TAU;
	g_params.pid_kv  = DEFAULT_PID_KV;   g_params.pid_turn = DEFAULT_PID_TURN;

	g_params.ly_gamma = DEFAULT_LY_GAMMA; g_params.ly_k = DEFAULT_LY_K; g_params.ly_h = DEFAULT_LY_H;

	g_params.po_krho    = DEFAULT_PO_KRHO;   g_params.po_kalpha  = DEFAULT_PO_KALPHA;
	g_params.po_kbeta   = DEFAULT_PO_KBETA;  g_params.po_reverse = DEFAULT_PO_REVERSE;

	g_params.smc_eta_w = DEFAULT_SMC_ETA_W;  g_params.smc_k_w = DEFAULT_SMC_K_W;
	g_params.smc_phi_w = DEFAULT_SMC_PHI_W;  g_params.smc_eta_v = DEFAULT_SMC_ETA_V;
	g_params.smc_k_v   = DEFAULT_SMC_K_V;    g_params.smc_phi_v = DEFAULT_SMC_PHI_V;
	g_params.smc_rho_min = DEFAULT_SMC_RHO_MIN;

	g_params.fz_rho_mid = DEFAULT_FZ_RHO_MID; g_params.fz_rho_far = DEFAULT_FZ_RHO_FAR;
	g_params.fz_alpha_s = DEFAULT_FZ_ALPHA_S; g_params.fz_alpha_b = DEFAULT_FZ_ALPHA_B;

	g_params.wh_kp = DEFAULT_WH_KP;           g_params.wh_ki = DEFAULT_WH_KI;
	g_params.wh_ff_gain = DEFAULT_WH_FF_GAIN; g_params.wh_ff_off = DEFAULT_WH_FF_OFFSET;
	g_params.wh_vmax = DEFAULT_WH_VMAX;       g_params.wh_vmin = DEFAULT_WH_VMIN;
	g_params.wh_lpf = DEFAULT_WH_LPF;         g_params.wh_slew = DEFAULT_WH_SLEW;
	g_params.wh_tref = DEFAULT_WH_TREF;

	g_params.safe_on = DEFAULT_SAFE_ON;       g_params.safe_mm = DEFAULT_SAFE_MM;
	g_params.safe_fmask = DEFAULT_SAFE_FRONT_MASK;
	g_params.safe_rmask = DEFAULT_SAFE_REAR_MASK;
	g_params.bump_g = DEFAULT_BUMP_G;         g_params.man_timeout = DEFAULT_MANUAL_TIMEOUT_MS;

	g_params.vbat_mon = DEFAULT_VBAT_MON; g_params.vbat_low = DEFAULT_VBAT_LOW;
	g_params.cur_mon  = DEFAULT_CUR_MON;

	g_params.tel_div = (float)DEFAULT_TEL_DIV;
	g_params.sen_div = (float)DEFAULT_SEN_DIV;
	g_params.tel_fmt = (float)DEFAULT_TEL_FORMAT;

	g_params.id_step_s = DEFAULT_ID_STEP_S;  g_params.id_pwm_max = DEFAULT_ID_PWM_MAX;
	g_params.wt_step_s = DEFAULT_WT_STEP_S;  g_params.wt_vmax = DEFAULT_WT_VMAX;
}

uint16_t Params_Count(void)
{
	return PARAM_COUNT;
}

const rover_param_desc_t *Params_GetByIndex(uint16_t idx)
{
	return (idx < PARAM_COUNT) ? &kTable[idx] : 0;
}

/* Comparacion sin distinguir mayusculas/minusculas (strcasecmp no siempre existe). */
static bool name_equal(const char *a, const char *b)
{
	while ((*a != '\0') && (*b != '\0')) {
		if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
		++a; ++b;
	}
	return (*a == '\0') && (*b == '\0');
}

const rover_param_desc_t *Params_Find(const char *name)
{
	uint16_t i;
	for (i = 0; i < PARAM_COUNT; ++i) {
		if (name_equal(kTable[i].name, name)) return &kTable[i];
	}
	return 0;
}

bool Params_Set(const char *name, float value, float *applied)
{
	const rover_param_desc_t *d = Params_Find(name);
	if (d == 0) return false;
	if (value < d->min) value = d->min;
	if (value > d->max) value = d->max;
	*(d->value) = value;
	if (applied) *applied = value;
	return true;
}
