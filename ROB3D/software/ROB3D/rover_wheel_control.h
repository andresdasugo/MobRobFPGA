/*
 * =====================================================================================
 *  ARCHIVO      : rover_wheel_control.h
 *  DESCRIPCION  : Control de BAJO NIVEL: convierte (v, w) del cuerpo en velocidades de cada
 *                 oruga y luego en comandos PWM con signo para el puente H.
 *
 *  CINEMATICA INVERSA (robot diferencial):
 *        v_der = v + w * L_ef / 2          v_izq = v - w * L_ef / 2
 *  Si alguna oruga supera wh_vmax, AMBAS se escalan por el mismo factor (se conserva la
 *  curvatura de la trayectoria).
 *
 *  CONTROLADORES DE RUEDA (WHEEL OPEN / WHEEL PI):
 *    WHEEL_CTRL_OPEN_LOOP  PWM = signo(v_ref) * (ff_off + ff_gain*|v_ref|)
 *                          Rapido y sin oscilaciones, pero no corrige cargas, bateria baja
 *                          ni diferencias entre motores.
 *    WHEEL_CTRL_PI         PWM = FF(v_ref) + Kp*e + Ki*integral(e),  e = v_m - v_medida
 *                          Corrige los errores del lazo abierto. Incluye anti-windup.
 *                          Es un PI de "2 grados de libertad con modelo de referencia":
 *                          v_m es la referencia filtrada con constante wh_tref (la respuesta
 *                          que se ESPERA del motor ante el feedforward). El feedforward hace
 *                          el trabajo rapido y la realimentacion solo corrige desviaciones
 *                          respecto a esa respuesta esperada, sin sobrepicos en los escalones.
 *  En ambos casos se limita el cambio de PWM por periodo (wh_slew) para proteger las cajas
 *  reductoras, y se satura a +-255.
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_WHEEL_CONTROL_H_
#define ROVER_WHEEL_CONTROL_H_

#include "rover_types.h"
#include "rover_pid.h"

typedef struct {
	rover_wheel_ctrl_id_t id;
	rover_pid_t pid_left, pid_right;
	rover_lr_t  ref_model;    /* referencia filtrada (modelo de referencia del lazo PI) */
	rover_lr_t  pwm;          /* ultimo PWM aplicado (con signo, -255..255) */
	bool        saturated;    /* algun PWM llego al limite                   */
} rover_wheel_ctrl_t;

void WheelCtrl_Init (rover_wheel_ctrl_t *wc, rover_wheel_ctrl_id_t id);
void WheelCtrl_Reset(rover_wheel_ctrl_t *wc);

/* (v,w) -> referencias de velocidad de cada oruga [m/s]. Devuelve true si hubo que escalar. */
bool WheelCtrl_InverseKinematics(const rover_velocities_t *cmd, rover_lr_t *ref);

/* Pre-alimentacion: PWM necesario (en lazo abierto) para una velocidad de oruga v [m/s]. */
float WheelCtrl_Feedforward(float v);

/* Calcula el PWM de cada lado a partir de las referencias y las velocidades medidas. */
void WheelCtrl_Update(rover_wheel_ctrl_t *wc, const rover_lr_t *ref, const rover_lr_t *meas,
                      float dt, rover_lr_t *pwm_out);

/* Aplica solo el limitador de pendiente y saturacion a un PWM deseado (modo IDENT). */
void WheelCtrl_DirectPwm(rover_wheel_ctrl_t *wc, const rover_lr_t *pwm_target, rover_lr_t *pwm_out);

const char *WheelCtrl_Name(rover_wheel_ctrl_id_t id);

#endif /* ROVER_WHEEL_CONTROL_H_ */
