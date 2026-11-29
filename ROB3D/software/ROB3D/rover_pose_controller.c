/*
 * =====================================================================================
 *  ARCHIVO      : rover_pose_controller.c
 *  DESCRIPCION  : Implementacion de los cinco controladores de pose (ver la cabecera).
 *                 Modulo PORTABLE (se prueba en el simulador de la carpeta sim/).
 *
 *  Todas las leyes reciben los errores (rho, alpha, beta, e_theta) ya calculados y
 *  devuelven (v, w). Los limites v_max y w_max se aplican aqui de forma que se conserve
 *  la CURVATURA w/v (ambas velocidades se escalan por el mismo factor): asi el robot sigue
 *  la misma trayectoria geometrica aunque mas despacio. La limitacion de ACELERACION se
 *  aplica despues, en rover_control.c, igual para todos los controladores.
 * =====================================================================================
 */
#include <math.h>
#include <string.h>
#include <ctype.h>
#include "rover_pose_controller.h"
#include "rover_params.h"
#include "rover_math.h"

/* --------------------------------------------------------------------------------- */
/*                               FUNCIONES AUXILIARES                                */
/* --------------------------------------------------------------------------------- */

/* Escala (v, w) por un mismo factor para que |v| <= vmax y |w| <= wmax. */
static void scale_to_limits(rover_velocities_t *o, float vmax, float wmax)
{
	float s = 1.0f;
	if ((vmax >= 0.0f) && (fabsf(o->v) > vmax) && (fabsf(o->v) > 0.0f)) s = fminf(s, vmax / fabsf(o->v));
	if ((wmax >= 0.0f) && (fabsf(o->w) > wmax) && (fabsf(o->w) > 0.0f)) s = fminf(s, wmax / fabsf(o->w));
	o->v *= s;
	o->w *= s;
}

void PoseCtrl_ComputeErrors(const rover_pose_t *pose, const rover_goal_t *goal, rover_pose_errors_t *err)
{
	float dx  = goal->x - pose->x;
	float dy  = goal->y - pose->y;
	float phi = atan2f(dy, dx);
	err->rho     = sqrtf(dx * dx + dy * dy);
	err->alpha   = wrap_angle(phi - pose->theta);
	err->beta    = wrap_angle(goal->theta - phi);
	err->e_theta = wrap_angle(goal->theta - pose->theta);
}

/* --------------------------------------------------------------------------------- */
/*                      CONTROLADOR 0 : PID DE ORIENTACION                           */
/* --------------------------------------------------------------------------------- */
/*  Idea: apuntar el robot hacia el objetivo con un PID sobre alfa y avanzar con una
 *  velocidad proporcional a la distancia. Si el objetivo esta muy de lado
 *  (|alfa| > pid_turn) primero gira en el sitio, para no describir arcos enormes.
 *      w = PID(alfa)
 *      v = min(v_max, kv*rho) * cos(alfa)      (0 si esta girando en el sitio)
 *  Es el controlador "clasico" del codigo original, corregido y ampliado.            */
static void law_pid(rover_pose_ctrl_t *pc, const rover_pose_errors_t *e, float dt, rover_velocities_t *o)
{
	rover_pid_gains_t g;
	uint8_t mode = (fabsf(e->alpha) > g_params.pid_turn) ? 0u : 1u;

	g.kp = g_params.pid_kp;  g.ki = g_params.pid_ki;  g.kd = g_params.pid_kd;
	g.tau = g_params.pid_tau;
	g.out_min = -g_params.w_max;
	g.out_max =  g_params.w_max;

	/* al cambiar entre "girar en el sitio" y "avanzar" se borra el integrador */
	if (mode != pc->pid_mode) {
		PID_Reset(&pc->heading_pid);
		pc->pid_mode = mode;
	}
	o->w = PID_Update(&pc->heading_pid, &g, e->alpha, dt);
	o->v = (mode == 0u) ? 0.0f : fminf(g_params.v_max, g_params.pid_kv * e->rho) * cosf(e->alpha);
}

/* --------------------------------------------------------------------------------- */
/*                 CONTROLADOR 1 : LYAPUNOV (Aicardi et al., 1995)                   */
/* --------------------------------------------------------------------------------- */
/*  Variables: e = rho, alfa, y theta_a = wrap(phi - theta_obj) = -beta.
 *  Funcion de Lyapunov candidata:   V = 1/2 * e^2 + 1/2 * (alfa^2 + h * theta_a^2)
 *  Ley de control:
 *      v = gamma * e * cos(alfa)
 *      w = k * alfa + gamma * cos(alfa) * (sin(alfa)/alfa) * (alfa + h * theta_a)
 *  Con gamma, k, h > 0 se obtiene dV/dt = -gamma*cos^2(alfa)*e^2 - k*alfa^2 <= 0, es decir,
 *  el error nunca crece y converge a cero (estabilidad asintotica global de la postura).
 *  Si el objetivo queda detras (cos(alfa) < 0), v sale negativa: el robot retrocede.
 *  NOTA: la version original usaba v = K1*l*(cos z + tan^2 z * cos z) = K1*l/cos(z), que
 *  diverge cuando z -> 90 grados. Se reemplazo por la ley publicada.                    */
static void law_lyapunov(const rover_pose_errors_t *e, rover_velocities_t *o)
{
	float theta_a = -e->beta;
	float ca = cosf(e->alpha);
	o->v = g_params.ly_gamma * e->rho * ca;
	o->w = g_params.ly_k * e->alpha
	     + g_params.ly_gamma * ca * sincf(e->alpha) * (e->alpha + g_params.ly_h * theta_a);
	scale_to_limits(o, g_params.v_max, g_params.w_max);
}

/* --------------------------------------------------------------------------------- */
/*        CONTROLADOR 2 : COORDENADAS POLARES (Astolfi 1999, Siegwart 2011)          */
/* --------------------------------------------------------------------------------- */
/*  Ley lineal:   v = k_rho * rho      w = k_alfa * alfa + k_beta * beta
 *  Sistema en lazo cerrado (ver manual):
 *      d(rho)/dt  = -k_rho * rho * cos(alfa)
 *      d(alfa)/dt =  k_rho * sin(alfa) - k_alfa * alfa - k_beta * beta
 *      d(beta)/dt = -k_rho * sin(alfa)
 *  Es localmente exponencialmente estable si  k_rho > 0,  k_beta < 0,  k_alfa - k_rho > 0.
 *  Si el objetivo esta detras (|alfa| > 90 grados) y po_reverse = 1 se conduce en reversa:
 *  v = -k_rho*rho y se usan alfa' = alfa + pi, beta' = beta + pi. El sentido se decide una
 *  sola vez por objetivo para evitar oscilaciones adelante/atras.                     */
static void law_polar(rover_pose_ctrl_t *pc, const rover_pose_errors_t *e, rover_velocities_t *o)
{
	float a = e->alpha, b = e->beta;
	if (!pc->dir_decided) {
		pc->dir = ((g_params.po_reverse > 0.5f) && (fabsf(e->alpha) > 0.5f * ROVER_PI)) ? -1.0f : 1.0f;
		pc->dir_decided = true;
	}
	if (pc->dir < 0.0f) {
		a = wrap_angle(a + ROVER_PI);
		b = wrap_angle(b + ROVER_PI);
	}
	o->v = pc->dir * g_params.po_krho * e->rho;
	o->w = g_params.po_kalpha * a + g_params.po_kbeta * b;
	scale_to_limits(o, g_params.v_max, g_params.w_max);
}

/* --------------------------------------------------------------------------------- */
/*              CONTROLADOR 3 : MODOS DESLIZANTES (SMC) CON CAPA LIMITE              */
/* --------------------------------------------------------------------------------- */
/*  Superficies deslizantes:  s_w = alfa   y   s_v = rho.
 *  Cinematica:  d(alfa)/dt = v*sin(alfa)/rho - w      d(rho)/dt = -v*cos(alfa)
 *  Se impone la "ley de alcance"  ds/dt = -eta*sat(s/Phi) - k*s, que lleva s a la capa
 *  limite |s| < Phi en tiempo finito aun con perturbaciones acotadas (patinaje, errores
 *  de modelo). Despejando:
 *      w = v*sin(alfa)/max(rho, rho_min)  +  eta_w*sat(alfa/Phi_w)  +  k_w*alfa
 *          \______ control equivalente ___/  \________ termino de conmutacion ________/
 *      v = (eta_v*sat(rho/Phi_v) + k_v*rho) * cos(alfa)     (0 si cos(alfa) < 0)
 *  La funcion sat() en lugar de signo() elimina el "chattering" que danaria los motores. */
static void law_smc(const rover_pose_errors_t *e, rover_velocities_t *o)
{
	float ca = cosf(e->alpha);
	float rho_eff = fmaxf(e->rho, g_params.smc_rho_min);
	if (ca > 0.0f) {
		o->v = (g_params.smc_eta_v * satf(e->rho / g_params.smc_phi_v) + g_params.smc_k_v * e->rho) * ca;
	} else {
		o->v = 0.0f;   /* primero orientarse hacia el objetivo */
	}
	o->v = clampf(o->v, 0.0f, g_params.v_max);
	o->w = o->v * sinf(e->alpha) / rho_eff
	     + g_params.smc_eta_w * satf(e->alpha / g_params.smc_phi_w)
	     + g_params.smc_k_w * e->alpha;
	o->w = clampf(o->w, -g_params.w_max, g_params.w_max);
}

/* --------------------------------------------------------------------------------- */
/*            CONTROLADOR 4 : LOGICA DIFUSA (Takagi-Sugeno de orden cero)            */
/* --------------------------------------------------------------------------------- */
/*  Entradas linguisticas:
 *     distancia rho : CERCA, MEDIA, LEJOS          (particion de Ruspini: suman 1)
 *     angulo alfa   : NG, NP, CERO, PP, PG          (negativo/positivo, grande/pequeno)
 *  Salidas: v y w como fraccion de v_max y w_max ("singletons" de la tabla de reglas).
 *  Inferencia: producto como operador Y, defuzzificacion por promedio ponderado.
 *  Como ambas particiones suman 1, la suma de pesos es 1 y la salida es una interpolacion
 *  suave de la tabla. 15 reglas, por ejemplo:
 *     SI rho es LEJOS y alfa es CERO  ENTONCES v = 1.00*v_max  y  w = 0
 *     SI rho es CERCA y alfa es PG    ENTONCES v = 0           y  w = +0.8*w_max         */
static const float kFzV[3][5] = {
	/*            NG     NP     CERO   PP     PG   */
	/* CERCA */ { 0.00f, 0.15f, 0.30f, 0.15f, 0.00f },
	/* MEDIA */ { 0.00f, 0.35f, 0.65f, 0.35f, 0.00f },
	/* LEJOS */ { 0.00f, 0.50f, 1.00f, 0.50f, 0.00f },
};
static const float kFzW[3][5] = {
	/* CERCA */ { -0.80f, -0.40f, 0.00f, 0.40f, 0.80f },
	/* MEDIA */ { -1.00f, -0.50f, 0.00f, 0.50f, 1.00f },
	/* LEJOS */ { -1.00f, -0.60f, 0.00f, 0.60f, 1.00f },
};

static void fuzzify_rho(float rho, float mu[3])
{
	float m = g_params.fz_rho_mid;
	float f = fmaxf(g_params.fz_rho_far, m + 0.01f);
	mu[0] = clampf(1.0f - rho / m, 0.0f, 1.0f);                         /* CERCA */
	mu[2] = clampf((rho - m) / (f - m), 0.0f, 1.0f);                    /* LEJOS */
	mu[1] = clampf(1.0f - mu[0] - mu[2], 0.0f, 1.0f);                   /* MEDIA */
}

static void fuzzify_alpha(float a, float mu[5])
{
	float s = g_params.fz_alpha_s;
	float b = fmaxf(g_params.fz_alpha_b, s + 0.01f);
	mu[0] = clampf((-a - s) / (b - s), 0.0f, 1.0f);                     /* NG   */
	mu[4] = clampf(( a - s) / (b - s), 0.0f, 1.0f);                     /* PG   */
	mu[2] = clampf(1.0f - fabsf(a) / s, 0.0f, 1.0f);                    /* CERO */
	mu[1] = (a < 0.0f) ? clampf(1.0f - mu[0] - mu[2], 0.0f, 1.0f) : 0.0f; /* NP */
	mu[3] = (a > 0.0f) ? clampf(1.0f - mu[4] - mu[2], 0.0f, 1.0f) : 0.0f; /* PP */
}

static void law_fuzzy(const rover_pose_errors_t *e, rover_velocities_t *o)
{
	float mr[3], ma[5], sw = 0.0f, sv = 0.0f, sww = 0.0f;
	int i, j;
	fuzzify_rho(e->rho, mr);
	fuzzify_alpha(e->alpha, ma);
	for (i = 0; i < 3; ++i) {
		for (j = 0; j < 5; ++j) {
			float wgt = mr[i] * ma[j];          /* grado de activacion de la regla (i,j) */
			sw  += wgt;
			sv  += wgt * kFzV[i][j];
			sww += wgt * kFzW[i][j];
		}
	}
	if (sw < 1.0e-6f) sw = 1.0e-6f;
	o->v = (sv  / sw) * g_params.v_max;
	o->w = (sww / sw) * g_params.w_max;
}

/* --------------------------------------------------------------------------------- */
/*                               INTERFAZ PUBLICA                                    */
/* --------------------------------------------------------------------------------- */

void PoseCtrl_Init(rover_pose_ctrl_t *pc, rover_controller_id_t id)
{
	memset(pc, 0, sizeof(*pc));
	pc->id = (id < CTRL_COUNT) ? id : CTRL_PID;
	PoseCtrl_NewGoal(pc);
}

void PoseCtrl_NewGoal(rover_pose_ctrl_t *pc)
{
	pc->stage       = POSE_STAGE_APPROACH;
	pc->pid_mode    = 0xFFu;   /* fuerza un reset del PID en la primera llamada */
	pc->dir_decided = false;
	pc->dir         = 1.0f;
	PID_Reset(&pc->heading_pid);
}

bool PoseCtrl_Run(rover_pose_ctrl_t *pc, const rover_pose_t *pose, const rover_goal_t *goal,
                  float dt, rover_velocities_t *out, rover_pose_errors_t *err)
{
	out->v = 0.0f;
	out->w = 0.0f;
	PoseCtrl_ComputeErrors(pose, goal, err);

	/* ---- Transiciones entre etapas ---- */
	if (pc->stage == POSE_STAGE_APPROACH && err->rho < goal->radius) {
		pc->stage = goal->final ? POSE_STAGE_FINAL : POSE_STAGE_DONE;
	} else if (pc->stage == POSE_STAGE_FINAL && err->rho > 2.5f * goal->radius) {
		/* el robot se alejo (empujon, patinaje): volver a aproximarse */
		pc->stage = POSE_STAGE_APPROACH;
		PoseCtrl_NewGoal(pc);
	}
	err->stage = pc->stage;

	switch (pc->stage) {
	case POSE_STAGE_APPROACH:
		switch (pc->id) {
		case CTRL_PID:      law_pid(pc, err, dt, out); break;
		case CTRL_LYAPUNOV: law_lyapunov(err, out);    break;
		case CTRL_POLAR:    law_polar(pc, err, out);   break;
		case CTRL_SMC:      law_smc(err, out);         break;
		case CTRL_FUZZY:    law_fuzzy(err, out);       break;
		default:            break;
		}
		return false;

	case POSE_STAGE_FINAL:
		/* etapa comun de orientacion final: girar en el sitio */
		if (fabsf(err->e_theta) < g_params.ang_tol) {
			pc->stage  = POSE_STAGE_DONE;
			err->stage = pc->stage;
			return true;
		}
		out->v = 0.0f;
		out->w = signf(err->e_theta) * fmaxf(g_params.final_kp * fabsf(err->e_theta), g_params.final_wmin);
		out->w = clampf(out->w, -g_params.w_max, g_params.w_max);
		return false;

	case POSE_STAGE_DONE:
	default:
		return true;
	}
}

const char *PoseCtrl_Name(rover_controller_id_t id)
{
	switch (id) {
	case CTRL_PID:      return "PID";
	case CTRL_LYAPUNOV: return "LYAPUNOV";
	case CTRL_POLAR:    return "POLAR";
	case CTRL_SMC:      return "SMC";
	case CTRL_FUZZY:    return "FUZZY";
	default:            return "?";
	}
}

/* Compara los primeros caracteres sin importar mayusculas ("lyap" == "LYAPUNOV"). */
static bool prefix_match(const char *s, const char *name, size_t min_len)
{
	size_t n = 0;
	while (s[n] != '\0') {
		if (name[n] == '\0') return false;
		if (toupper((unsigned char)s[n]) != (unsigned char)name[n]) return false;
		++n;
	}
	return n >= min_len;
}

rover_controller_id_t PoseCtrl_FromString(const char *s)
{
	int i;
	if ((s[0] >= '0') && (s[0] <= '9') && (s[1] == '\0')) {
		i = s[0] - '0';
		return (i < (int)CTRL_COUNT) ? (rover_controller_id_t)i : CTRL_COUNT;
	}
	for (i = 0; i < (int)CTRL_COUNT; ++i) {
		if (prefix_match(s, PoseCtrl_Name((rover_controller_id_t)i), 3)) return (rover_controller_id_t)i;
	}
	if (prefix_match(s, "SLIDING", 3)) return CTRL_SMC;
	if (prefix_match(s, "DIFUSO", 3))  return CTRL_FUZZY;
	return CTRL_COUNT;
}
