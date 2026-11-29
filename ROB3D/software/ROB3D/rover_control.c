/*
 * =====================================================================================
 *  ARCHIVO      : rover_control.c
 *  DESCRIPCION  : Lazo de control y maquina de estados de experimentos (ver rover_control.h).
 *                 Modulo PORTABLE: el mismo archivo se compila en el Nios II y en el
 *                 simulador de PC (sim/), lo que permite probar toda la logica sin el robot.
 *
 *  DIAGRAMA DE ESTADOS:
 *
 *          START (comando / KEY0)                llego / timeout / STOP / KEY0 / KEY1
 *     IDLE ----------------------->  RUNNING  ------------------------------------> IDLE
 *      ^  (motores apagados)          (control activo)    (se envia $SUM con indices)
 *      |__ MOTOR l r ms (prueba de motores, solo en IDLE)
 * =====================================================================================
 */
#include <math.h>
#include <string.h>
#include "rover_control.h"
#include "rover_params.h"
#include "rover_math.h"
#include "rover_odometry.h"
#include "rover_pose_controller.h"
#include "rover_wheel_control.h"
#include "rover_mission.h"
#include "rover_logger.h"
#include "rover_hw.h"
#include "rover_port.h"
#include "rover_sensing.h"

/* -------------------------------- ESTADO PRIVADO ---------------------------------- */

/* Configuracion elegida para el proximo experimento (la escribe el supervisor). */
typedef struct {
	rover_controller_id_t ctrl;
	rover_mode_t          mode;
	rover_wheel_ctrl_id_t wheel;
} control_cfg_t;

/* Peticiones pendientes (las escribe el supervisor, las consume Control_Step). */
typedef struct {
	bool     start, stop, reset_odom;
	bool     motor_test;
	int16_t  mt_left, mt_right;
	uint32_t mt_ms;
	float    man_v, man_w;
	uint32_t man_t_ms;
} control_req_t;

static control_cfg_t          s_cfg;          /* protegido con seccion critica */
static control_req_t          s_req;          /* protegido con seccion critica */
static rover_mission_t        s_path;         /* puntos de MODE_PATH (solo en IDLE) */
static rover_control_status_t s_status;       /* protegido con seccion critica */

/* Lo siguiente solo lo usa la tarea de control (no necesita proteccion). */
static rover_exp_state_t   s_state;
static rover_odometry_t    s_odom;
static rover_pose_ctrl_t   s_pose_ctrl;
static rover_wheel_ctrl_t  s_wheel_ctrl;
static rover_mission_t     s_mission;
static rover_metrics_t     s_metrics;
static log_exp_meta_t      s_meta;
static rover_velocities_t  s_cmd_prev;        /* comando anterior (limitador de aceleracion) */
static uint32_t            s_t0_ms;           /* inicio del experimento */
static uint32_t            s_k;               /* numero de muestra */
static uint16_t            s_exp_counter;
static bool                s_safety_front_prev, s_safety_rear_prev, s_bump_prev;
static rover_end_reason_t  s_last_end;
/* prueba de motores */
static bool                s_mt_active;
static int16_t             s_mt_left, s_mt_right;
static uint32_t            s_mt_end_ms;

static const float kDt = (float)CONTROL_PERIOD_MS / 1000.0f;   /* periodo [s] */

/* ------------------------------ PETICIONES (API) ---------------------------------- */

bool Control_RequestStart(void)
{
	bool ok;
	Port_EnterCritical();
	ok = (s_status.state != EXP_RUNNING);
	if (ok) s_req.start = true;
	Port_ExitCritical();
	return ok;
}

void Control_RequestStop(void)
{
	Port_EnterCritical();
	s_req.stop = true;
	s_req.motor_test = false;
	Port_ExitCritical();
}

void Control_RequestResetOdometry(void)
{
	Port_EnterCritical();
	s_req.reset_odom = true;
	Port_ExitCritical();
}

/* Macro auxiliar: cambia un campo de s_cfg solo si no hay experimento en curso. */
#define SET_CFG_IF_IDLE(field, val)                         \
	do {                                                    \
		bool ok_;                                           \
		Port_EnterCritical();                               \
		ok_ = (s_status.state != EXP_RUNNING);              \
		if (ok_) { s_cfg.field = (val); s_status.field = (val); } \
		Port_ExitCritical();                                \
		return ok_;                                         \
	} while (0)

bool Control_SetController(rover_controller_id_t id)
{
	if (id >= CTRL_COUNT) return false;
	SET_CFG_IF_IDLE(ctrl, id);
}

bool Control_SetMode(rover_mode_t mode)
{
	if (mode >= MODE_COUNT) return false;
	SET_CFG_IF_IDLE(mode, mode);
}

bool Control_SetWheelCtrl(rover_wheel_ctrl_id_t id)
{
	if (id >= WHEEL_CTRL_COUNT) return false;
	SET_CFG_IF_IDLE(wheel, id);
}

bool Control_PathClear(void)
{
	bool ok;
	Port_EnterCritical();
	ok = (s_status.state != EXP_RUNNING);
	if (ok) { Mission_Clear(&s_path); s_status.path_count = 0; }
	Port_ExitCritical();
	return ok;
}

bool Control_PathAdd(float x, float y, float theta_rad)
{
	bool ok;
	Port_EnterCritical();
	ok = (s_status.state != EXP_RUNNING) && Mission_Add(&s_path, x, y, theta_rad);
	s_status.path_count = s_path.count;
	Port_ExitCritical();
	return ok;
}

void Control_ManualCommand(float v, float w)
{
	Port_EnterCritical();
	s_req.man_v = v;
	s_req.man_w = w;
	s_req.man_t_ms = Port_TimeMs();
	Port_ExitCritical();
}

bool Control_RequestMotorTest(int16_t pwm_left, int16_t pwm_right, uint32_t ms)
{
	bool ok;
	Port_EnterCritical();
	ok = (s_status.state != EXP_RUNNING);
	if (ok) {
		s_req.motor_test = true;
		s_req.mt_left = pwm_left;
		s_req.mt_right = pwm_right;
		s_req.mt_ms = ms;
	}
	Port_ExitCritical();
	return ok;
}

void Control_GetStatus(rover_control_status_t *st)
{
	Port_EnterCritical();
	*st = s_status;
	Port_ExitCritical();
}

/* ------------------------------ INICIALIZACION ------------------------------------ */

void Control_Init(void)
{
	rover_pose_t origin = { 0.0f, 0.0f, 0.0f };
	memset(&s_req, 0, sizeof(s_req));
	memset(&s_status, 0, sizeof(s_status));
	s_cfg.ctrl  = CTRL_PID;
	s_cfg.mode  = MODE_GOAL;
	s_cfg.wheel = WHEEL_CTRL_PI;
	s_status.ctrl  = s_cfg.ctrl;
	s_status.mode  = s_cfg.mode;
	s_status.wheel = s_cfg.wheel;
	s_state = EXP_IDLE;
	s_exp_counter = 0;
	s_last_end = END_NONE;
	s_mt_active = false;
	Mission_Clear(&s_path);
	Odometry_Reset(&s_odom, &origin);
	PoseCtrl_Init(&s_pose_ctrl, CTRL_PID);
	WheelCtrl_Init(&s_wheel_ctrl, WHEEL_CTRL_PI);
	Metrics_Reset(&s_metrics);
}

/* --------------------------- INICIO / FIN DE EXPERIMENTO -------------------------- */

static void experiment_start(uint32_t now)
{
	rover_pose_t origin = { 0.0f, 0.0f, 0.0f };
	control_cfg_t cfg;

	Port_EnterCritical();
	cfg = s_cfg;
	Port_ExitCritical();

	s_exp_counter++;
	s_meta.exp_id = s_exp_counter;
	s_meta.ctrl   = cfg.ctrl;
	s_meta.mode   = cfg.mode;
	s_meta.wheel  = cfg.wheel;
	s_meta.t0_ms  = now;

	/* El marco del mundo se fija en la pose inicial: el robot empieza en (0,0,0). */
	Odometry_Reset(&s_odom, &origin);

	/* Construir la mision segun el modo */
	switch (cfg.mode) {
	case MODE_SQUARE:
		Mission_BuildSquare(&s_mission, g_params.square_side);
		break;
	case MODE_PATH:
		Port_EnterCritical();
		s_mission = s_path;
		Port_ExitCritical();
		if (s_mission.count == 0) {
			Log_Event("WARN", "PATH_EMPTY_USING_GOAL", 0);
			Mission_BuildGoal(&s_mission, g_params.goal_x, g_params.goal_y, DEG2RAD(g_params.goal_th_deg));
		} else {
			Mission_Finalize(&s_mission);
		}
		break;
	case MODE_GOAL:
	case MODE_MANUAL:
	case MODE_IDENT:
	case MODE_WHEELTEST:
	default:
		Mission_BuildGoal(&s_mission, g_params.goal_x, g_params.goal_y, DEG2RAD(g_params.goal_th_deg));
		break;
	}

	PoseCtrl_Init(&s_pose_ctrl, cfg.ctrl);
	WheelCtrl_Init(&s_wheel_ctrl, cfg.wheel);
	Metrics_Reset(&s_metrics);
	s_cmd_prev.v = s_cmd_prev.w = 0.0f;
	s_t0_ms = now;
	s_k = 0;
	s_safety_front_prev = s_safety_rear_prev = s_bump_prev = false;
	s_mt_active = false;

	Log_ExperimentStart(&s_meta, &s_mission);
	s_state = EXP_RUNNING;
}

static void experiment_finish(rover_end_reason_t reason)
{
	Hw_MotorsStop();
	WheelCtrl_Reset(&s_wheel_ctrl);
	s_cmd_prev.v = s_cmd_prev.w = 0.0f;
	s_last_end = reason;
	Log_ExperimentEnd(&s_meta, &s_metrics, reason);
	s_state = EXP_IDLE;
}

/* ------------------------------ CAPA DE SEGURIDAD --------------------------------- */

/* true si algun sensor de la mascara ve un obstaculo mas cerca que safe_mm. */
static bool obstacle_in(const rover_sensors_t *sens, uint32_t mask)
{
	int i;
	for (i = 0; i < ULTRASONIC_COUNT; ++i) {
		if ((mask & (1u << i)) && (sens->us_valid_mask & (1u << i))) {
			if ((float)sens->us_mm[i] < g_params.safe_mm) return true;
		}
	}
	return false;
}

/* --------------------------- SECUENCIAS DE PRUEBA --------------------------------- */

/* IDENT: escalones de PWM alternando el sentido (+a, -a, +2a, -2a ...) para que el robot
 * no se aleje. Devuelve false al terminar la secuencia. */
static bool ident_sequence(float t_s, rover_lr_t *pwm)
{
	uint32_t idx = (uint32_t)(t_s / g_params.id_step_s);
	float level, sign;
	if (idx >= IDENT_STEPS) return false;
	level = g_params.id_pwm_max * (float)(idx / 2u + 1u) / (float)(IDENT_STEPS / 2u);
	sign  = ((idx % 2u) == 0u) ? 1.0f : -1.0f;
	pwm->left = pwm->right = sign * level;
	return true;
}

/* WHEEL: escalones de velocidad de oruga alternando el sentido. */
static bool wheeltest_sequence(float t_s, rover_lr_t *ref)
{
	uint32_t idx = (uint32_t)(t_s / g_params.wt_step_s);
	float level, sign;
	if (idx >= WHEELTEST_STEPS) return false;
	level = g_params.wt_vmax * (float)(idx / 2u + 1u) / (float)(WHEELTEST_STEPS / 2u);
	sign  = ((idx % 2u) == 0u) ? 1.0f : -1.0f;
	ref->left = ref->right = sign * level;
	return true;
}

/* ------------------------------- EXPERIMENTO -------------------------------------- */

static void experiment_step(uint32_t now, const rover_sensors_t *sens,
                            const rover_encoders_raw_t *raw, float manual_v, float manual_w,
                            uint32_t manual_t)
{
	rover_velocities_t  cmd = { 0.0f, 0.0f };
	rover_pose_errors_t err;
	rover_lr_t          ref = { 0.0f, 0.0f }, pwm = { 0.0f, 0.0f };
	const rover_goal_t *goal = Mission_Current(&s_mission);
	float   t_s = (float)(now - s_t0_ms) / 1000.0f;
	bool    finished = false, pose_mode = false, direct_pwm = false, wheel_only = false;
	uint8_t flags = 0;
	log_sample_t smp;

	memset(&err, 0, sizeof(err));

	/* ------------- a) comando de alto nivel segun el modo ------------- */
	switch (s_meta.mode) {
	case MODE_GOAL:
	case MODE_SQUARE:
	case MODE_PATH:
		pose_mode = true;
		if (PoseCtrl_Run(&s_pose_ctrl, &s_odom.pose, goal, kDt, &cmd, &err)) {
			if (Mission_Advance(&s_mission)) {
				/* waypoint intermedio cumplido: pasar al siguiente sin detenerse */
				Log_Event("WP", "REACHED", (int32_t)s_mission.index - 1);
				goal = Mission_Current(&s_mission);
				PoseCtrl_NewGoal(&s_pose_ctrl);
				(void)PoseCtrl_Run(&s_pose_ctrl, &s_odom.pose, goal, kDt, &cmd, &err);
			} else {
				finished = true;      /* ultimo objetivo cumplido */
				cmd.v = cmd.w = 0.0f;
			}
		}
		break;

	case MODE_MANUAL:
		PoseCtrl_ComputeErrors(&s_odom.pose, goal, &err);
		if ((now - manual_t) < (uint32_t)g_params.man_timeout) {
			cmd.v = manual_v;
			cmd.w = manual_w;
		}
		break;

	case MODE_IDENT:
		PoseCtrl_ComputeErrors(&s_odom.pose, goal, &err);
		direct_pwm = true;
		if (!ident_sequence(t_s, &pwm)) finished = true;
		break;

	case MODE_WHEELTEST:
		PoseCtrl_ComputeErrors(&s_odom.pose, goal, &err);
		wheel_only = true;
		if (!wheeltest_sequence(t_s, &ref)) finished = true;
		break;

	default:
		finished = true;
		break;
	}

	/* ------------- b) limites comunes de velocidad y aceleracion ------------- */
	if (!direct_pwm && !wheel_only) {
		float v_t = clampf(cmd.v, -g_params.v_max, g_params.v_max);
		float w_t = clampf(cmd.w, -g_params.w_max, g_params.w_max);
		float v_l = rate_limit(s_cmd_prev.v, v_t, g_params.acc_v * kDt);
		float w_l = rate_limit(s_cmd_prev.w, w_t, g_params.acc_w * kDt);
		if (fabsf(v_l - cmd.v) > 1e-4f) flags |= FLAG_SAT_V;
		if (fabsf(w_l - cmd.w) > 1e-4f) flags |= FLAG_SAT_W;
		cmd.v = v_l;
		cmd.w = w_l;

		/* ------------- c) capa de seguridad por ultrasonido ------------- */
		if (g_params.safe_on > 0.5f) {
			bool front = obstacle_in(sens, (uint32_t)g_params.safe_fmask);
			bool rear  = obstacle_in(sens, (uint32_t)g_params.safe_rmask);
			if (front && cmd.v > 0.0f) { cmd.v = 0.0f; flags |= FLAG_SAFETY_FRONT; }
			if (rear  && cmd.v < 0.0f) { cmd.v = 0.0f; flags |= FLAG_SAFETY_REAR;  }
			if ((flags & FLAG_SAFETY_FRONT) && !s_safety_front_prev) {
				Log_Event("SAFETY", "FRONT_STOP", 0);
				s_metrics.safety_events++;
			}
			if ((flags & FLAG_SAFETY_REAR) && !s_safety_rear_prev) {
				Log_Event("SAFETY", "REAR_STOP", 0);
				s_metrics.safety_events++;
			}
			s_safety_front_prev = (flags & FLAG_SAFETY_FRONT) != 0u;
			s_safety_rear_prev  = (flags & FLAG_SAFETY_REAR)  != 0u;
		}
		s_cmd_prev = cmd;

		/* ------------- d) cinematica inversa ------------- */
		(void)WheelCtrl_InverseKinematics(&cmd, &ref);
	}

	/* ------------- d') controlador de rueda -> PWM ------------- */
	if (finished) {
		ref.left = ref.right = 0.0f;
		pwm.left = pwm.right = 0.0f;
		WheelCtrl_Reset(&s_wheel_ctrl);
	} else if (direct_pwm) {
		WheelCtrl_DirectPwm(&s_wheel_ctrl, &pwm, &pwm);
	} else {
		WheelCtrl_Update(&s_wheel_ctrl, &ref, &s_odom.speed, kDt, &pwm);
	}
	if (s_wheel_ctrl.saturated) flags |= FLAG_SAT_PWM;
	if (err.stage == POSE_STAGE_FINAL && pose_mode) flags |= FLAG_FINAL_STAGE;
	if (sens->bump) {
		flags |= FLAG_BUMP;
		if (!s_bump_prev) Log_Event("BUMP", "ACCEL", 0);   /* solo al empezar el golpe */
	}
	s_bump_prev = sens->bump;

	Hw_MotorsSet((int16_t)lroundf(pwm.left), (int16_t)lroundf(pwm.right));

	/* ------------- e) indices de desempeno ------------- */
	{
		float power = 0.0f;
		if (g_params.cur_mon > 0.5f && sens->adc_ok) {
			power = sens->vbat_v * (fabsf(sens->i_left_a) + fabsf(sens->i_right_a));
		}
		Metrics_Update(&s_metrics, kDt, err.rho, err.alpha, err.e_theta, err.stage,
		               (uint8_t)(s_mission.index + 1u) >= s_mission.count,
		               cmd.v, cmd.w, pwm.left, pwm.right, s_odom.path_m, power);
	}

	/* ------------- f) registro de la muestra ------------- */
	smp.k      = s_k++;
	smp.t_ms   = now - s_t0_ms;
	smp.stage  = err.stage;
	smp.wp     = s_mission.index;
	smp.flags  = flags;
	smp.reserved = 0;
	smp.x = s_odom.pose.x;  smp.y = s_odom.pose.y;  smp.th = s_odom.pose.theta;
	smp.xg = goal ? goal->x : 0.0f;
	smp.yg = goal ? goal->y : 0.0f;
	smp.thg = goal ? goal->theta : 0.0f;
	smp.rho = err.rho;  smp.alpha = err.alpha;  smp.eth = err.e_theta;
	smp.v = cmd.v;  smp.w = cmd.w;
	smp.vl_ref = ref.left;  smp.vr_ref = ref.right;
	smp.vl = s_odom.speed.left;  smp.vr = s_odom.speed.right;
	smp.pwm_l = (int16_t)lroundf(pwm.left);
	smp.pwm_r = (int16_t)lroundf(pwm.right);
	smp.e_l1 = raw->l1;  smp.e_l2 = raw->l2;  smp.e_r1 = raw->r1;  smp.e_r2 = raw->r2;
	Log_Sample(&smp);

	/* actualizar estado publico (banderas) */
	Port_EnterCritical();
	s_status.flags = flags;
	Port_ExitCritical();

	/* ------------- g) condiciones de fin ------------- */
	if (finished) {
		experiment_finish(END_REACHED);
	} else if (t_s > g_params.exp_timeout) {
		experiment_finish(END_TIMEOUT);
	}
}

/* ------------------------------- PASO DE CONTROL ---------------------------------- */

void Control_Step(void)
{
	uint32_t now = Port_TimeMs();
	rover_encoders_raw_t raw;
	rover_sensors_t sens;
	control_req_t req;

	/* 1) encoders + odometria (siempre) */
	Hw_EncodersRead(&raw);
	Odometry_Update(&s_odom, &raw, kDt);

	/* 2) sensores */
	Sensing_GetSnapshot(&sens);

	/* 3) peticiones del supervisor (se copian y se borran de forma atomica) */
	Port_EnterCritical();
	req = s_req;
	s_req.start = s_req.stop = s_req.reset_odom = s_req.motor_test = false;
	Port_ExitCritical();

	if (req.stop) {
		s_mt_active = false;
		if (s_state == EXP_RUNNING) experiment_finish(END_ABORTED);
		Hw_MotorsStop();
	}
	if (req.reset_odom && s_state != EXP_RUNNING) {
		rover_pose_t origin = { 0.0f, 0.0f, 0.0f };
		Odometry_Reset(&s_odom, &origin);
	}
	if (req.start && s_state != EXP_RUNNING) {
		experiment_start(now);
	}
	if (req.motor_test && s_state != EXP_RUNNING) {
		s_mt_active = true;
		s_mt_left   = req.mt_left;
		s_mt_right  = req.mt_right;
		s_mt_end_ms = now + req.mt_ms;
		Log_Event("MOTOR_TEST", "START", req.mt_left * 1000 + req.mt_right);
	}

	/* 4) experimento o reposo */
	if (s_state == EXP_RUNNING) {
		experiment_step(now, &sens, &raw, req.man_v, req.man_w, req.man_t_ms);
	} else if (s_mt_active) {
		if ((int32_t)(now - s_mt_end_ms) >= 0) {
			s_mt_active = false;
			Hw_MotorsStop();
			Log_Event("MOTOR_TEST", "END", 0);
		} else {
			Hw_MotorsSet(s_mt_left, s_mt_right);
		}
	} else {
		Hw_MotorsStop();
		WheelCtrl_Reset(&s_wheel_ctrl);
	}

	/* 5) publicar estado */
	Port_EnterCritical();
	s_status.state       = s_state;
	s_status.exp_id      = s_exp_counter;
	s_status.last_end    = s_last_end;
	s_status.pose        = s_odom.pose;
	s_status.speed       = s_odom.speed;
	s_status.ticks_left  = s_odom.ticks_left;
	s_status.ticks_right = s_odom.ticks_right;
	s_status.wp_index    = s_mission.index;
	s_status.wp_count    = s_mission.count;
	s_status.t_exp_s     = (s_state == EXP_RUNNING) ? (float)(now - s_t0_ms) / 1000.0f : s_status.t_exp_s;
	s_status.motor_test  = s_mt_active;
	s_status.last_metrics = s_metrics;
	if (s_state != EXP_RUNNING) s_status.flags = 0;
	Port_ExitCritical();
}
