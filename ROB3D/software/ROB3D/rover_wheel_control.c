/*
 * =====================================================================================
 *  ARCHIVO      : rover_wheel_control.c
 *  DESCRIPCION  : Implementacion del control de bajo nivel de las orugas.
 *                 Modulo PORTABLE.
 *
 *  CAMBIOS respecto a SetMobileRobotVelocity() original:
 *    - Unidades coherentes: referencia y medicion en m/s (antes rad/s contra mm/s).
 *    - Cada lado tiene su propio sentido de giro (antes solo 4 combinaciones fijas), por lo
 *      que se pueden ejecutar arcos hacia atras y giros con radio arbitrario.
 *    - El PID original tenia limite inferior 0: no podia frenar activamente. Ahora la salida
 *      es simetrica (-255..255) y el signo selecciona el sentido del puente H.
 *    - Se integro la curva de pre-alimentacion (feedforward) que estaba comentada.
 * =====================================================================================
 */
#include <math.h>
#include "rover_wheel_control.h"
#include "rover_params.h"
#include "rover_math.h"

void WheelCtrl_Init(rover_wheel_ctrl_t *wc, rover_wheel_ctrl_id_t id)
{
	wc->id = (id < WHEEL_CTRL_COUNT) ? id : WHEEL_CTRL_PI;
	WheelCtrl_Reset(wc);
}

void WheelCtrl_Reset(rover_wheel_ctrl_t *wc)
{
	PID_Reset(&wc->pid_left);
	PID_Reset(&wc->pid_right);
	wc->pwm.left = wc->pwm.right = 0.0f;
	wc->ref_model.left = wc->ref_model.right = 0.0f;
	wc->saturated = false;
}

bool WheelCtrl_InverseKinematics(const rover_velocities_t *cmd, rover_lr_t *ref)
{
	float half = 0.5f * g_params.track_eff;
	float m;
	ref->right = cmd->v + cmd->w * half;
	ref->left  = cmd->v - cmd->w * half;
	m = fmaxf(fabsf(ref->left), fabsf(ref->right));
	if (m > g_params.wh_vmax && m > 0.0f) {
		float s = g_params.wh_vmax / m;
		ref->left  *= s;
		ref->right *= s;
		return true;
	}
	return false;
}

float WheelCtrl_Feedforward(float v)
{
	if (fabsf(v) < g_params.wh_vmin) return 0.0f;
	return signf(v) * (g_params.wh_ff_off + g_params.wh_ff_gain * fabsf(v));
}

/* Limitador de pendiente + saturacion final; actualiza la bandera de saturacion. */
static float finish_pwm(rover_wheel_ctrl_t *wc, float prev, float target)
{
	float out = rate_limit(prev, target, g_params.wh_slew);
	if (out >  (float)PWM_MAX) { out =  (float)PWM_MAX; wc->saturated = true; }
	if (out < -(float)PWM_MAX) { out = -(float)PWM_MAX; wc->saturated = true; }
	return out;
}

/* Controla un lado. 'model' es la referencia filtrada de ese lado (se actualiza aqui). */
static float side_update(rover_wheel_ctrl_t *wc, rover_pid_t *pid, float *model, float ref, float meas, float dt)
{
	float ff = WheelCtrl_Feedforward(ref);
	float a  = dt / (g_params.wh_tref + dt);     /* filtro del modelo de referencia */
	rover_pid_gains_t g;

	if (fabsf(ref) < g_params.wh_vmin) {
		/* referencia nula: apagar y vaciar el integrador para que el robot no "repte" */
		PID_Reset(pid);
		*model = 0.0f;
		return 0.0f;
	}
	*model += a * (ref - *model);
	if (wc->id == WHEEL_CTRL_OPEN_LOOP) {
		return ff;
	}
	/* PI alrededor de la pre-alimentacion. Los limites del PID se desplazan con el FF
	 * para que FF + PID quede dentro de +-255 (asi el anti-windup actua correctamente). */
	g.kp = g_params.wh_kp;
	g.ki = g_params.wh_ki;
	g.kd = 0.0f;
	g.tau = 0.0f;
	g.out_min = -(float)PWM_MAX - ff;
	g.out_max =  (float)PWM_MAX - ff;
	return ff + PID_Update(pid, &g, *model - meas, dt);
}

/* Anti-windup por INTEGRACION CONDICIONAL: si el limitador de pendiente o la saturacion
 * impidieron aplicar el PWM deseado Y el error empuja en ese mismo sentido, se deshace la
 * integracion de este periodo (el integrador queda "congelado"). Asi el integrador no se
 * carga durante las rampas ni en saturacion, que es lo que producia sobrepicos de ~40 %.
 * (El anti-windup interno del PID solo ve los limites +-255, no el limitador de pendiente.) */
static void conditional_integration(rover_wheel_ctrl_t *wc, rover_pid_t *pid, float integ_before,
                                    float err, float desired, float applied)
{
	float blocked = desired - applied;     /* > 0: se queria mas PWM del que se aplico */
	if (wc->id != WHEEL_CTRL_PI) return;
	if ((blocked > 0.5f && err > 0.0f) || (blocked < -0.5f && err < 0.0f)) {
		pid->integrator = integ_before;
	}
}

void WheelCtrl_Update(rover_wheel_ctrl_t *wc, const rover_lr_t *ref, const rover_lr_t *meas,
                      float dt, rover_lr_t *pwm_out)
{
	float tl, tr;
	float il = wc->pid_left.integrator, ir = wc->pid_right.integrator;
	wc->saturated = false;
	tl = side_update(wc, &wc->pid_left,  &wc->ref_model.left,  ref->left,  meas->left,  dt);
	tr = side_update(wc, &wc->pid_right, &wc->ref_model.right, ref->right, meas->right, dt);
	wc->pwm.left  = finish_pwm(wc, wc->pwm.left,  tl);
	wc->pwm.right = finish_pwm(wc, wc->pwm.right, tr);
	conditional_integration(wc, &wc->pid_left,  il, wc->ref_model.left  - meas->left,  tl, wc->pwm.left);
	conditional_integration(wc, &wc->pid_right, ir, wc->ref_model.right - meas->right, tr, wc->pwm.right);
	*pwm_out = wc->pwm;
}

void WheelCtrl_DirectPwm(rover_wheel_ctrl_t *wc, const rover_lr_t *pwm_target, rover_lr_t *pwm_out)
{
	wc->saturated = false;
	wc->pwm.left  = finish_pwm(wc, wc->pwm.left,  pwm_target->left);
	wc->pwm.right = finish_pwm(wc, wc->pwm.right, pwm_target->right);
	*pwm_out = wc->pwm;
}

const char *WheelCtrl_Name(rover_wheel_ctrl_id_t id)
{
	return (id == WHEEL_CTRL_OPEN_LOOP) ? "OPEN" : "PI";
}
