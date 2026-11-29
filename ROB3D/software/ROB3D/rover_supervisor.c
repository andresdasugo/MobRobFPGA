/*
 * =====================================================================================
 *  ARCHIVO      : rover_supervisor.c
 *  DESCRIPCION  : Implementacion del supervisor (ver rover_supervisor.h). Modulo PORTABLE.
 * =====================================================================================
 */
#include <string.h>
#include "rover_supervisor.h"
#include "rover_control.h"
#include "rover_logger.h"
#include "rover_linebuf.h"
#include "rover_comm.h"
#include "rover_hw.h"
#include "rover_port.h"
#include "rover_params.h"
#include "rover_sensing.h"
#include "rover_pose_controller.h"
#include "rover_wheel_control.h"
#include "rover_math.h"

#define STATUS_PERIOD_MS     1000u   /* $STA una vez por segundo                       */
#define KEY_GUARD_MS         300u    /* ignora rebotes de pulsadores dentro de este tiempo */
#define RX_LED_MS            100u
#define MAX_CMDS_PER_STEP    4u

static uint8_t  s_last_sw;
static uint32_t s_step;
static uint32_t s_last_status_ms;
static uint32_t s_last_key_ms;
static uint32_t s_rx_led_until;
static uint8_t  s_led_override;
static uint32_t s_led_override_until;
static bool     s_vbat_low_reported;
static bool     s_dumping;

/* ------------------------------ SWITCHES ------------------------------------------ */

/* Traduce SW[3:0] a controlador + modo y lo aplica (si el robot esta detenido). */
static void apply_switches(uint8_t sw, bool announce)
{
	uint8_t sel = sw & 0x07u;
	bool square = (sw & 0x08u) != 0u;
	bool ok = true;

	if (sel <= 4u) {
		ok &= Control_SetController((rover_controller_id_t)sel);
		ok &= Control_SetMode(square ? MODE_SQUARE : MODE_GOAL);
	} else if (sel == 5u) {
		ok &= Control_SetMode(MODE_IDENT);
	} else if (sel == 6u) {
		ok &= Control_SetMode(MODE_WHEELTEST);
	} else {
		ok &= Control_SetMode(MODE_MANUAL);
	}
	if (announce) {
		Log_Event("SW", ok ? "APPLIED" : "IGNORED_RUNNING", sw);
	}
}

/* ------------------------------- LEDs --------------------------------------------- */

static void update_leds(uint32_t now, const rover_control_status_t *st, const rover_sensors_t *sens)
{
	uint8_t leds = 0, code;
	bool alarm;

	if (s_led_override_until != 0u && (int32_t)(now - s_led_override_until) < 0) {
		Hw_LedsWrite(s_led_override);
		return;
	}
	s_led_override_until = 0u;

	if (((now / 500u) & 1u) != 0u) leds |= 0x01u;                 /* LED0: latido      */
	if (st->state == EXP_RUNNING) leds |= 0x02u;                  /* LED1: en marcha   */
	if (st->last_end == END_REACHED && st->state != EXP_RUNNING) leds |= 0x04u; /* LED2 */
	alarm = (st->flags & (FLAG_SAFETY_FRONT | FLAG_SAFETY_REAR | FLAG_BUMP)) != 0u;
	if (g_params.vbat_mon > 0.5f && sens->adc_ok && sens->vbat_v < g_params.vbat_low) {
		alarm = alarm || (((now / 250u) & 1u) != 0u);             /* parpadeo rapido   */
	}
	if (alarm) leds |= 0x08u;                                     /* LED3: alarma      */
	if ((int32_t)(now - s_rx_led_until) < 0) leds |= 0x10u;       /* LED4: radio       */

	/* LED7..5: codigo de seleccion (mismo significado que SW[2:0]) */
	switch (st->mode) {
	case MODE_IDENT:     code = 5u; break;
	case MODE_WHEELTEST: code = 6u; break;
	case MODE_MANUAL:    code = 7u; break;
	default:             code = (uint8_t)st->ctrl; break;
	}
	leds |= (uint8_t)(code << 5);
	Hw_LedsWrite(leds);
}

/* ------------------------------ API PUBLICA --------------------------------------- */

void Supervisor_LedOverride(uint8_t mask, uint32_t ms)
{
	s_led_override = mask;
	s_led_override_until = Port_TimeMs() + ms;
	if (s_led_override_until == 0u) s_led_override_until = 1u;
}

bool Supervisor_StartDump(void)
{
	rover_control_status_t st;
	Control_GetStatus(&st);
	if (st.state == EXP_RUNNING) return false;
	s_dumping = Log_DumpBegin();
	return s_dumping;
}

void Supervisor_SendStatus(void)
{
	rover_control_status_t st;
	rover_sensors_t sens;
	comm_stats_t cs;
	char txt[COMM_LINE_MAX];
	linebuf_t lb;

	Control_GetStatus(&st);
	Sensing_GetSnapshot(&sens);
	Comm_GetStats(&cs);

	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$STA,");
	LB_UInt(&lb, Port_TimeMs());                       LB_Sep(&lb);
	LB_Str(&lb, (st.state == EXP_RUNNING) ? "RUN" : "IDLE"); LB_Sep(&lb);
	LB_UInt(&lb, st.exp_id);                           LB_Sep(&lb);
	LB_Str(&lb, PoseCtrl_Name(st.ctrl));               LB_Sep(&lb);
	LB_Str(&lb, Log_ModeName(st.mode));                LB_Sep(&lb);
	LB_Str(&lb, WheelCtrl_Name(st.wheel));             LB_Sep(&lb);
	LB_Float(&lb, st.pose.x, 3);                       LB_Sep(&lb);
	LB_Float(&lb, st.pose.y, 3);                       LB_Sep(&lb);
	LB_Float(&lb, RAD2DEG(st.pose.theta), 1);          LB_Sep(&lb);
	LB_UInt(&lb, st.wp_index);                         LB_Sep(&lb);
	LB_UInt(&lb, st.wp_count);                         LB_Sep(&lb);
	LB_Float(&lb, st.t_exp_s, 1);                      LB_Sep(&lb);
	LB_Str(&lb, Log_EndName(st.last_end));             LB_Sep(&lb);
	LB_UInt(&lb, Hw_SwitchesRead());                   LB_Sep(&lb);
	LB_Float(&lb, sens.vbat_v, 2);                     LB_Sep(&lb);
	LB_UInt(&lb, cs.tx_dropped);                       LB_Sep(&lb);
	LB_UInt(&lb, cs.rx_lines);
	(void)Comm_SendLine(LB_CStr(&lb), lb.len);
}

void Supervisor_SendSensorsNow(void)
{
	rover_sensors_t sens;
	Sensing_GetSnapshot(&sens);
	Log_Sensors(&sens);
}

void Supervisor_Init(void)
{
	s_step = 0;
	s_last_status_ms = 0;
	s_last_key_ms = 0;
	s_rx_led_until = 0;
	s_led_override_until = 0;
	s_vbat_low_reported = false;
	s_dumping = false;
	s_last_sw = Hw_SwitchesRead();
	apply_switches(s_last_sw, false);
}

void Supervisor_Step(void)
{
	uint32_t now = Port_TimeMs();
	rover_control_status_t st;
	rover_sensors_t sens;
	uint8_t keys, sw;
	uint32_t sen_div;
	unsigned n;

	s_step++;
	Control_GetStatus(&st);
	Sensing_GetSnapshot(&sens);

	/* ---------- 1) pulsadores ---------- */
	keys = Hw_KeyEventsGet();
	if (keys != 0u && (now - s_last_key_ms) > KEY_GUARD_MS) {
		s_last_key_ms = now;
		if (keys & HW_KEY1) {                       /* emergencia: tiene prioridad */
			Control_RequestStop();
			Control_RequestResetOdometry();
			Log_Event("KEY", "KEY1_ESTOP", 0);
		} else if (keys & HW_KEY0) {
			if (st.state == EXP_RUNNING) {
				Control_RequestStop();
				Log_Event("KEY", "KEY0_STOP", 0);
			} else {
				(void)Control_RequestStart();
				Log_Event("KEY", "KEY0_START", 0);
			}
		}
	}

	/* ---------- 2) switches (solo se aplican al cambiar) ---------- */
	sw = Hw_SwitchesRead();
	if (sw != s_last_sw) {
		s_last_sw = sw;
		apply_switches(sw, true);
	}

	/* ---------- 3) comandos recibidos por radio ---------- */
	for (n = 0; n < MAX_CMDS_PER_STEP; ++n) {
		char line[COMM_RX_LINE_MAX];
		if (Comm_ReceiveLine(line, sizeof(line)) == 0u) break;
		s_rx_led_until = now + RX_LED_MS;
		Commands_Execute(line);
	}

	/* ---------- 4) descarga del registro en RAM ---------- */
	if (s_dumping) {
		uint16_t room = Comm_TxFree();
		room = (room > 8u) ? (uint16_t)(room - 8u) : 0u;   /* dejar sitio a otros mensajes */
		s_dumping = Log_DumpStep(room);
	}

	/* ---------- 5) telemetria de sensores ---------- */
	sen_div = (uint32_t)(g_params.sen_div + 0.5f);
	if (sen_div > 0u && (s_step % sen_div) == 0u && !s_dumping) {
		Log_Sensors(&sens);
	}

	/* ---------- 6) estado periodico ---------- */
	if ((now - s_last_status_ms) >= STATUS_PERIOD_MS) {
		s_last_status_ms = now;
		if (!s_dumping) Supervisor_SendStatus();
	}

	/* ---------- 7) bateria ---------- */
	if (g_params.vbat_mon > 0.5f && sens.adc_ok) {
		if (sens.vbat_v < g_params.vbat_low && !s_vbat_low_reported) {
			s_vbat_low_reported = true;
			Log_Event("BATTERY", "LOW_mV", (int32_t)(sens.vbat_v * 1000.0f));
		} else if (sens.vbat_v > g_params.vbat_low + 0.2f) {
			s_vbat_low_reported = false;
		}
	}

	/* ---------- 8) LEDs ---------- */
	update_leds(now, &st, &sens);
}
