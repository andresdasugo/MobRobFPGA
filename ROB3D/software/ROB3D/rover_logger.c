/*
 * =====================================================================================
 *  ARCHIVO      : rover_logger.c
 *  DESCRIPCION  : Implementacion del registro de datos (ver rover_logger.h).
 *                 Modulo PORTABLE. Cada funcion arma su linea en un buffer LOCAL (en la pila)
 *                 y la entrega a Comm_SendLine(), por lo que puede llamarse desde cualquier tarea.
 * =====================================================================================
 */
#include <string.h>
#include "rover_logger.h"
#include "rover_linebuf.h"
#include "rover_comm.h"
#include "rover_port.h"
#include "rover_params.h"
#include "rover_math.h"
#include "rover_pose_controller.h"
#include "rover_wheel_control.h"
#include "rover_comm_msgs.h"

/* ------------------------------ REGISTRO EN RAM ----------------------------------- */
/* Arreglo estatico: el enlazador lo ubica en la SDRAM (32 MB) del DE0-Nano. */
static log_sample_t s_ram[LOG_RAM_SAMPLES];
static uint32_t     s_ram_count;        /* muestras guardadas del ultimo experimento */
static bool         s_ram_overflow;
static uint32_t     s_dump_index;
static bool         s_dump_active;
static uint16_t     s_exp_id;

/* Nombres de columnas (deben coincidir EXACTAMENTE con el orden de escritura). */
static const char kTelColumns[] =
	"k,t_ms,stage,wp,x,y,th,xg,yg,thg,rho,alpha,eth,v,w,vl_ref,vr_ref,vl,vr,"
	"pwm_l,pwm_r,enc_l1,enc_l2,enc_r1,enc_r2,flags";
static const char kSenColumns[] =
	"t_ms,us1,us2,us3,us4,us5,us6,us7,us8,us_valid,ax,ay,az,pitch,roll,"
	"adc0,adc1,adc2,adc3,adc4,adc5,adc6,adc7,vbat,i_l,i_r,gps_fix,gps_sats,lat,lon,gps_speed";
static const char kSumColumns[] =
	"exp,ctrl,mode,wheel,end,t_s,path_m,iae,ise,itae,iae_alpha,eff_v,eff_pwm,tv_w,"
	"final_rho,final_eth_deg,arrive_eth_deg,max_pwm,energy_j,samples,safety_events";

const char *Log_ModeName(rover_mode_t m)
{
	switch (m) {
	case MODE_GOAL:      return "GOAL";
	case MODE_SQUARE:    return "SQUARE";
	case MODE_PATH:      return "PATH";
	case MODE_IDENT:     return "IDENT";
	case MODE_WHEELTEST: return "WHEEL";
	case MODE_MANUAL:    return "MANUAL";
	default:             return "?";
	}
}

const char *Log_EndName(rover_end_reason_t r)
{
	switch (r) {
	case END_REACHED: return "REACHED";
	case END_TIMEOUT: return "TIMEOUT";
	case END_ABORTED: return "ABORTED";
	default:          return "NONE";
	}
}

/* Envia la linea armada en lb. */
static void send(linebuf_t *lb)
{
	(void)Comm_SendLine(LB_CStr(lb), lb->len);
}

void Log_Init(void)
{
	s_ram_count    = 0;
	s_ram_overflow = false;
	s_dump_active  = false;
	s_dump_index   = 0;
	s_exp_id       = 0;
}

void Log_Boot(void)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$BOOT,");
	LB_Str(&lb, ROVER_FW_VERSION);
	LB_Sep(&lb);  LB_UInt(&lb, ROVER_ROBOT_ID);
	LB_Sep(&lb);  LB_UInt(&lb, CONTROL_PERIOD_MS);
	LB_Sep(&lb);  LB_UInt(&lb, LOG_RAM_SAMPLES);
	send(&lb);
}

void Log_Headers(void)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt)); LB_Str(&lb, "$HDR,TEL,"); LB_Str(&lb, kTelColumns); send(&lb);
	LB_Init(&lb, txt, sizeof(txt)); LB_Str(&lb, "$HDR,SEN,"); LB_Str(&lb, kSenColumns); send(&lb);
	LB_Init(&lb, txt, sizeof(txt)); LB_Str(&lb, "$HDR,SUM,"); LB_Str(&lb, kSumColumns); send(&lb);
}

/* Lista todos los parametros en lineas $PAR de longitud segura. */
void Log_Params(uint16_t exp_id)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	uint16_t i, n = Params_Count();
	bool open = false;

	for (i = 0; i < n; ++i) {
		const rover_param_desc_t *d = Params_GetByIndex(i);
		if (!open) {
			LB_Init(&lb, txt, sizeof(txt));
			LB_Str(&lb, "$PAR,");
			LB_UInt(&lb, exp_id);
			open = true;
		}
		LB_Sep(&lb);
		LB_Str(&lb, d->name);
		LB_Char(&lb, '=');
		LB_Float(&lb, *(d->value), 4);
		if (lb.len > (COMM_LINE_MAX - 60)) {   /* cerrar la linea antes de llenarla */
			send(&lb);
			open = false;
		}
	}
	if (open) send(&lb);
}

void Log_ExperimentStart(const log_exp_meta_t *meta, const rover_mission_t *mission)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	uint8_t i;

	s_ram_count    = 0;
	s_ram_overflow = false;
	s_exp_id       = meta->exp_id;

	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$EXP,");
	LB_UInt(&lb, meta->exp_id);                     LB_Sep(&lb);
	LB_Str(&lb, PoseCtrl_Name(meta->ctrl));         LB_Sep(&lb);
	LB_Str(&lb, Log_ModeName(meta->mode));          LB_Sep(&lb);
	LB_Str(&lb, WheelCtrl_Name(meta->wheel));       LB_Sep(&lb);
	LB_UInt(&lb, CONTROL_PERIOD_MS);                LB_Sep(&lb);
	LB_UInt(&lb, meta->t0_ms);                      LB_Sep(&lb);
	LB_UInt(&lb, mission ? mission->count : 0u);    LB_Sep(&lb);
	LB_Str(&lb, ROVER_FW_VERSION);
	send(&lb);

	if (mission) {
		for (i = 0; i < mission->count; ++i) {
			LB_Init(&lb, txt, sizeof(txt));
			LB_Str(&lb, "$WPT,");
			LB_UInt(&lb, meta->exp_id);                    LB_Sep(&lb);
			LB_UInt(&lb, i);                               LB_Sep(&lb);
			LB_Float(&lb, mission->wp[i].x, 4);            LB_Sep(&lb);
			LB_Float(&lb, mission->wp[i].y, 4);            LB_Sep(&lb);
			LB_Float(&lb, mission->wp[i].theta, 4);        LB_Sep(&lb);
			LB_UInt(&lb, mission->wp[i].final ? 1u : 0u);
			send(&lb);
		}
	}
	Log_Params(meta->exp_id);
	Log_Headers();
}

/* Escribe los campos de una muestra (comun a $TEL y $DMP). */
static void format_sample(linebuf_t *lb, const char *tag, const log_sample_t *s)
{
	LB_Str(lb, tag);
	LB_Sep(lb); LB_UInt(lb, s->k);
	LB_Sep(lb); LB_UInt(lb, s->t_ms);
	LB_Sep(lb); LB_UInt(lb, s->stage);
	LB_Sep(lb); LB_UInt(lb, s->wp);
	LB_Sep(lb); LB_Float(lb, s->x, 4);
	LB_Sep(lb); LB_Float(lb, s->y, 4);
	LB_Sep(lb); LB_Float(lb, s->th, 4);
	LB_Sep(lb); LB_Float(lb, s->xg, 3);
	LB_Sep(lb); LB_Float(lb, s->yg, 3);
	LB_Sep(lb); LB_Float(lb, s->thg, 3);
	LB_Sep(lb); LB_Float(lb, s->rho, 4);
	LB_Sep(lb); LB_Float(lb, s->alpha, 4);
	LB_Sep(lb); LB_Float(lb, s->eth, 4);
	LB_Sep(lb); LB_Float(lb, s->v, 4);
	LB_Sep(lb); LB_Float(lb, s->w, 4);
	LB_Sep(lb); LB_Float(lb, s->vl_ref, 4);
	LB_Sep(lb); LB_Float(lb, s->vr_ref, 4);
	LB_Sep(lb); LB_Float(lb, s->vl, 4);
	LB_Sep(lb); LB_Float(lb, s->vr, 4);
	LB_Sep(lb); LB_Int(lb, s->pwm_l);
	LB_Sep(lb); LB_Int(lb, s->pwm_r);
	LB_Sep(lb); LB_Int(lb, s->e_l1);
	LB_Sep(lb); LB_Int(lb, s->e_l2);
	LB_Sep(lb); LB_Int(lb, s->e_r1);
	LB_Sep(lb); LB_Int(lb, s->e_r2);
	LB_Sep(lb); LB_UInt(lb, s->flags);
}

void Log_Sample(const log_sample_t *s)
{
	uint32_t div = (uint32_t)(g_params.tel_div + 0.5f);

	/* 1) guardar en RAM */
	if (s_ram_count < LOG_RAM_SAMPLES) {
		s_ram[s_ram_count++] = *s;
	} else if (!s_ram_overflow) {
		s_ram_overflow = true;
		Log_Event("LOG", "RAM_FULL", (int32_t)LOG_RAM_SAMPLES);
	}

	/* 2) enviar por radio cada 'tel_div' muestras */
	if (div == 0u) div = 1u;
	if ((s->k % div) != 0u) return;

	if (g_params.tel_fmt > 0.5f) {
		/* formato JSON heredado del firmware 1.x (mm y rad, enteros) */
		RoverSendMsg_CONTROL_OUTPUT(ROVER_ROBOT_ID, ROVER_BASE_STATION_ID,
			(int32_t)(s->x * 1000.0f), (int32_t)(s->y * 1000.0f), s->th,
			(int32_t)(s->v * 1000.0f), s->w,
			(int32_t)((s->xg - s->x) * 1000.0f), (int32_t)((s->yg - s->y) * 1000.0f), s->eth);
		RoverSendMsg_MOTOR_TELEM(ROVER_ROBOT_ID, ROVER_BASE_STATION_ID,
			(int32_t)(s->vl * 1000.0f), (int32_t)(s->vr * 1000.0f), s->pwm_l, s->pwm_r,
			s->e_l1, s->e_l2, s->e_r1, s->e_r2);
	} else {
		char txt[COMM_LINE_MAX];
		linebuf_t lb;
		LB_Init(&lb, txt, sizeof(txt));
		format_sample(&lb, "$TEL", s);
		send(&lb);
	}
}

void Log_ExperimentEnd(const log_exp_meta_t *meta, const rover_metrics_t *m, rover_end_reason_t reason)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$SUM");
	LB_Sep(&lb); LB_UInt (&lb, meta->exp_id);
	LB_Sep(&lb); LB_Str  (&lb, PoseCtrl_Name(meta->ctrl));
	LB_Sep(&lb); LB_Str  (&lb, Log_ModeName(meta->mode));
	LB_Sep(&lb); LB_Str  (&lb, WheelCtrl_Name(meta->wheel));
	LB_Sep(&lb); LB_Str  (&lb, Log_EndName(reason));
	LB_Sep(&lb); LB_Float(&lb, m->t_s, 3);
	LB_Sep(&lb); LB_Float(&lb, m->path_m, 4);
	LB_Sep(&lb); LB_Float(&lb, m->iae, 5);
	LB_Sep(&lb); LB_Float(&lb, m->ise, 5);
	LB_Sep(&lb); LB_Float(&lb, m->itae, 4);
	LB_Sep(&lb); LB_Float(&lb, m->iae_alpha, 4);
	LB_Sep(&lb); LB_Float(&lb, m->eff_v, 5);
	LB_Sep(&lb); LB_Float(&lb, m->eff_pwm, 4);
	LB_Sep(&lb); LB_Float(&lb, m->tv_w, 4);
	LB_Sep(&lb); LB_Float(&lb, m->final_rho, 4);
	LB_Sep(&lb); LB_Float(&lb, RAD2DEG(m->final_eth), 2);
	LB_Sep(&lb); LB_Float(&lb, m->arrived ? RAD2DEG(m->arrive_eth) : 0.0f, 2);
	LB_Sep(&lb); LB_Float(&lb, m->max_pwm, 0);
	LB_Sep(&lb); LB_Float(&lb, m->energy_j, 3);
	LB_Sep(&lb); LB_UInt (&lb, m->samples);
	LB_Sep(&lb); LB_UInt (&lb, m->safety_events);
	send(&lb);
}

void Log_Sensors(const rover_sensors_t *s)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	int i;
	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$SEN");
	LB_Sep(&lb); LB_UInt(&lb, s->t_ms);
	for (i = 0; i < ULTRASONIC_COUNT; ++i) {
		LB_Sep(&lb);
		LB_UInt(&lb, s->us_mm[i]);
	}
	LB_Sep(&lb); LB_UInt(&lb, s->us_valid_mask);
	LB_Sep(&lb); LB_Float(&lb, s->ax_g, 3);
	LB_Sep(&lb); LB_Float(&lb, s->ay_g, 3);
	LB_Sep(&lb); LB_Float(&lb, s->az_g, 3);
	LB_Sep(&lb); LB_Float(&lb, RAD2DEG(s->pitch_rad), 1);
	LB_Sep(&lb); LB_Float(&lb, RAD2DEG(s->roll_rad), 1);
	for (i = 0; i < ADC_CHANNELS; ++i) {
		LB_Sep(&lb);
		LB_UInt(&lb, s->adc_raw[i]);
	}
	LB_Sep(&lb); LB_Float(&lb, s->vbat_v, 2);
	LB_Sep(&lb); LB_Float(&lb, s->i_left_a, 2);
	LB_Sep(&lb); LB_Float(&lb, s->i_right_a, 2);
	LB_Sep(&lb); LB_UInt(&lb, s->gps.fix);
	LB_Sep(&lb); LB_UInt(&lb, s->gps.satellites);
	LB_Sep(&lb); LB_Double(&lb, s->gps.lat_deg, 7);
	LB_Sep(&lb); LB_Double(&lb, s->gps.lon_deg, 7);
	LB_Sep(&lb); LB_Float(&lb, s->gps.speed_mps, 2);
	send(&lb);
}

void Log_Event(const char *type, const char *text, int32_t value)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$EVT,");
	LB_UInt(&lb, Port_TimeMs());  LB_Sep(&lb);
	LB_Str(&lb, type);            LB_Sep(&lb);
	LB_Str(&lb, text);            LB_Sep(&lb);
	LB_Int(&lb, value);
	send(&lb);
}

/* ----------------------------------- DUMP ----------------------------------------- */

bool Log_DumpBegin(void)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	s_dump_index  = 0;
	s_dump_active = true;
	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$DMPBEGIN,");
	LB_UInt(&lb, s_exp_id);       LB_Sep(&lb);
	LB_UInt(&lb, s_ram_count);    LB_Sep(&lb);
	LB_UInt(&lb, s_ram_overflow ? 1u : 0u);
	send(&lb);
	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$HDR,DMP,");
	LB_Str(&lb, kTelColumns);
	send(&lb);
	return true;
}

bool Log_DumpStep(uint16_t max_lines)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	if (!s_dump_active) return false;
	while ((max_lines > 0u) && (s_dump_index < s_ram_count)) {
		LB_Init(&lb, txt, sizeof(txt));
		format_sample(&lb, "$DMP", &s_ram[s_dump_index]);
		if (!Comm_SendLine(LB_CStr(&lb), lb.len)) {
			return true;   /* cola llena: reintentar esta misma muestra la proxima vez */
		}
		s_dump_index++;
		max_lines--;
	}
	if (s_dump_index >= s_ram_count) {
		LB_Init(&lb, txt, sizeof(txt));
		LB_Str(&lb, "$DMPEND,");
		LB_UInt(&lb, s_exp_id);  LB_Sep(&lb);
		LB_UInt(&lb, s_ram_count);
		if (Comm_SendLine(LB_CStr(&lb), lb.len)) {
			s_dump_active = false;
		}
	}
	return s_dump_active;
}

bool Log_DumpActive(void)
{
	return s_dump_active;
}

uint32_t Log_RamCount(void)
{
	return s_ram_count;
}
