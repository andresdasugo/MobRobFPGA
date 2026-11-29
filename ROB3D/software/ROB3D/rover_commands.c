/*
 * =====================================================================================
 *  ARCHIVO      : rover_commands.c
 *  DESCRIPCION  : Interprete de comandos de texto recibidos por radio (XBee).
 *
 *  Un comando es UNA linea de texto: palabra clave + argumentos separados por espacios
 *  (o comas). No distingue mayusculas/minusculas. Ejemplos:
 *        CTRL LYAPUNOV            GOAL 1.5 0.5 90          SET pid_kp 2.5        START
 *  Cada comando responde:
 *        $ACK,<COMANDO>,<detalle>      si se ejecuto
 *        $ERR,<COMANDO>,<motivo>       si no se pudo ejecutar
 *  Lista completa: comando HELP o la tabla del manual.
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#include <string.h>
#include <ctype.h>
#include "rover_supervisor.h"
#include "rover_control.h"
#include "rover_logger.h"
#include "rover_linebuf.h"
#include "rover_comm.h"
#include "rover_hw.h"
#include "rover_port.h"
#include "rover_params.h"
#include "rover_parsers.h"
#include "rover_sensing.h"
#include "rover_pose_controller.h"
#include "rover_wheel_control.h"
#include "rover_math.h"

#define MAX_TOKENS 6

/* ------------------------------ RESPUESTAS ---------------------------------------- */

static void reply(const char *kind, const char *cmd, const char *detail)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt));
	LB_Char(&lb, '$');
	LB_Str(&lb, kind);   LB_Sep(&lb);
	LB_Str(&lb, cmd);
	if (detail && detail[0] != '\0') { LB_Sep(&lb); LB_Str(&lb, detail); }
	(void)Comm_SendLine(LB_CStr(&lb), lb.len);
}
#define ACK(cmd, d)  reply("ACK", (cmd), (d))
#define ERR(cmd, d)  reply("ERR", (cmd), (d))

static void reply_param(const rover_param_desc_t *d)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt));
	LB_Str(&lb, "$PRM,");
	LB_Str(&lb, d->name);            LB_Sep(&lb);
	LB_Float(&lb, *(d->value), 5);   LB_Sep(&lb);
	LB_Float(&lb, d->min, 3);        LB_Sep(&lb);
	LB_Float(&lb, d->max, 3);        LB_Sep(&lb);
	LB_Str(&lb, d->help);
	(void)Comm_SendLine(LB_CStr(&lb), lb.len);
}

static void info(const char *text)
{
	reply("INF", text, 0);
}

/* ------------------------------ UTILIDADES ---------------------------------------- */

/* Divide 'buf' en palabras (modifica buf). Convierte la primera a mayusculas. */
static int tokenize(char *buf, char *tok[], int max_tok)
{
	int n = 0;
	char *p = buf;
	while (*p != '\0' && n < max_tok) {
		while (*p == ' ' || *p == '\t' || *p == ',' || *p == ';') ++p;
		if (*p == '\0') break;
		tok[n++] = p;
		while (*p != '\0' && *p != ' ' && *p != '\t' && *p != ',' && *p != ';') ++p;
		if (*p != '\0') *p++ = '\0';
	}
	if (n > 0) {
		char *c;
		for (c = tok[0]; *c != '\0'; ++c) *c = (char)toupper((unsigned char)*c);
	}
	return n;
}

static bool eq(const char *a, const char *b)
{
	while (*a && *b) {
		if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) return false;
		++a; ++b;
	}
	return *a == *b;
}

static bool arg_float(int ntok, char *tok[], int i, float *out)
{
	return (i < ntok) && Parse_Float(tok[i], out);
}

static rover_mode_t mode_from_string(const char *s)
{
	if (eq(s, "GOAL")   || eq(s, "0")) return MODE_GOAL;
	if (eq(s, "SQUARE") || eq(s, "1")) return MODE_SQUARE;
	if (eq(s, "PATH")   || eq(s, "2")) return MODE_PATH;
	if (eq(s, "IDENT")  || eq(s, "3")) return MODE_IDENT;
	if (eq(s, "WHEEL")  || eq(s, "WHEELTEST") || eq(s, "4")) return MODE_WHEELTEST;
	if (eq(s, "MANUAL") || eq(s, "5")) return MODE_MANUAL;
	return MODE_COUNT;
}

/* --------------------------------- AYUDA ------------------------------------------ */

static const char *const kHelp[] = {
	"START | STOP | ESTOP            iniciar / detener experimento",
	"CTRL PID|LYAPUNOV|POLAR|SMC|FUZZY  (o 0..4) controlador de pose",
	"WHEEL OPEN|PI                   controlador de velocidad de orugas",
	"MODE GOAL|SQUARE|PATH|IDENT|WHEEL|MANUAL",
	"GOAL x y theta_deg              objetivo (y MODE GOAL)",
	"WPCLR | WPADD x y th_deg | WPLIST   puntos de la mision PATH",
	"VW v w                          comando manual (MODE MANUAL)",
	"SET nombre valor | GET nombre | PARAMS | DEFAULTS",
	"RESET                           reiniciar odometria a (0,0,0)",
	"DUMP                            descargar registro en RAM",
	"STATUS | SEN | ENC | STATS | PING | HELP",
	"MOTOR pwmL pwmR ms              prueba de motores (detenido)",
	"LED mascara ms                  prueba de LEDs",
};

/* ------------------------------- EJECUCION ---------------------------------------- */

void Commands_Execute(const char *line)
{
	char buf[COMM_RX_LINE_MAX];
	char *tok[MAX_TOKENS];
	char detail[COMM_LINE_MAX];
	linebuf_t lb;
	int  ntok;
	const char *cmd;
	float a = 0.0f, b = 0.0f, c = 0.0f;

	strncpy(buf, line, sizeof(buf) - 1u);
	buf[sizeof(buf) - 1u] = '\0';
	ntok = tokenize(buf, tok, MAX_TOKENS);
	if (ntok == 0) return;
	cmd = tok[0];
	LB_Init(&lb, detail, sizeof(detail));

	/* ---------------- experimento ---------------- */
	if (eq(cmd, "START")) {
		if (Control_RequestStart()) ACK(cmd, ""); else ERR(cmd, "RUNNING");
	}
	else if (eq(cmd, "STOP") || eq(cmd, "ESTOP")) {
		Control_RequestStop();
		ACK(cmd, "");
	}
	else if (eq(cmd, "CTRL")) {
		rover_controller_id_t id = (ntok > 1) ? PoseCtrl_FromString(tok[1]) : CTRL_COUNT;
		if (id >= CTRL_COUNT) ERR(cmd, "UNKNOWN");
		else if (!Control_SetController(id)) ERR(cmd, "RUNNING");
		else ACK(cmd, PoseCtrl_Name(id));
	}
	else if (eq(cmd, "WHEEL")) {
		rover_wheel_ctrl_id_t id = WHEEL_CTRL_COUNT;
		if (ntok > 1) {
			if (eq(tok[1], "OPEN") || eq(tok[1], "0")) id = WHEEL_CTRL_OPEN_LOOP;
			if (eq(tok[1], "PI")   || eq(tok[1], "1")) id = WHEEL_CTRL_PI;
		}
		if (id >= WHEEL_CTRL_COUNT) ERR(cmd, "UNKNOWN");
		else if (!Control_SetWheelCtrl(id)) ERR(cmd, "RUNNING");
		else ACK(cmd, WheelCtrl_Name(id));
	}
	else if (eq(cmd, "MODE")) {
		rover_mode_t m = (ntok > 1) ? mode_from_string(tok[1]) : MODE_COUNT;
		if (m >= MODE_COUNT) ERR(cmd, "UNKNOWN");
		else if (!Control_SetMode(m)) ERR(cmd, "RUNNING");
		else ACK(cmd, Log_ModeName(m));
	}
	else if (eq(cmd, "GOAL")) {
		if (!arg_float(ntok, tok, 1, &a) || !arg_float(ntok, tok, 2, &b)) { ERR(cmd, "ARGS"); return; }
		if (!arg_float(ntok, tok, 3, &c)) c = 0.0f;
		if (!Control_SetMode(MODE_GOAL)) { ERR(cmd, "RUNNING"); return; }
		(void)Params_Set("goal_x", a, 0);
		(void)Params_Set("goal_y", b, 0);
		(void)Params_Set("goal_th", c, 0);
		LB_Float(&lb, g_params.goal_x, 3); LB_Sep(&lb);
		LB_Float(&lb, g_params.goal_y, 3); LB_Sep(&lb);
		LB_Float(&lb, g_params.goal_th_deg, 1);
		ACK(cmd, detail);
	}
	else if (eq(cmd, "WPCLR")) {
		if (Control_PathClear()) ACK(cmd, ""); else ERR(cmd, "RUNNING");
	}
	else if (eq(cmd, "WPADD")) {
		rover_control_status_t st;
		if (!arg_float(ntok, tok, 1, &a) || !arg_float(ntok, tok, 2, &b)) { ERR(cmd, "ARGS"); return; }
		if (!arg_float(ntok, tok, 3, &c)) c = 0.0f;
		if (!Control_PathAdd(a, b, DEG2RAD(c))) { ERR(cmd, "FULL_OR_RUNNING"); return; }
		Control_GetStatus(&st);
		LB_UInt(&lb, st.path_count);
		ACK(cmd, detail);
	}
	else if (eq(cmd, "WPLIST")) {
		rover_control_status_t st;
		Control_GetStatus(&st);
		LB_UInt(&lb, st.path_count);
		ACK(cmd, detail);
	}
	else if (eq(cmd, "VW")) {
		if (!arg_float(ntok, tok, 1, &a) || !arg_float(ntok, tok, 2, &b)) { ERR(cmd, "ARGS"); return; }
		Control_ManualCommand(a, b);
		/* sin ACK para no saturar la radio: VW se envia muchas veces por segundo */
	}
	/* ---------------- parametros ---------------- */
	else if (eq(cmd, "SET")) {
		float applied = 0.0f;
		if (ntok < 3 || !Parse_Float(tok[2], &a)) { ERR(cmd, "ARGS"); return; }
		if (!Params_Set(tok[1], a, &applied)) { ERR(cmd, "UNKNOWN_PARAM"); return; }
		LB_Str(&lb, tok[1]); LB_Sep(&lb); LB_Float(&lb, applied, 5);
		ACK(cmd, detail);
		Log_Event("PARAM", tok[1], (int32_t)(applied * 1000.0f));
	}
	else if (eq(cmd, "GET")) {
		const rover_param_desc_t *d = (ntok > 1) ? Params_Find(tok[1]) : 0;
		if (d == 0) ERR(cmd, "UNKNOWN_PARAM"); else reply_param(d);
	}
	else if (eq(cmd, "PARAMS")) {
		Log_Params(0);
	}
	else if (eq(cmd, "DEFAULTS")) {
		rover_control_status_t st;
		Control_GetStatus(&st);
		if (st.state == EXP_RUNNING) { ERR(cmd, "RUNNING"); return; }
		Params_LoadDefaults();
		ACK(cmd, "");
	}
	/* ---------------- utilidades ---------------- */
	else if (eq(cmd, "RESET")) {
		Control_RequestResetOdometry();
		ACK(cmd, "");
	}
	else if (eq(cmd, "DUMP")) {
		if (Supervisor_StartDump()) ACK(cmd, ""); else ERR(cmd, "RUNNING");
	}
	else if (eq(cmd, "STATUS")) {
		Supervisor_SendStatus();
	}
	else if (eq(cmd, "SEN")) {
		Supervisor_SendSensorsNow();
	}
	else if (eq(cmd, "ENC")) {
		rover_control_status_t st;
		Control_GetStatus(&st);
		LB_Int(&lb, st.ticks_left);              LB_Sep(&lb);
		LB_Int(&lb, st.ticks_right);             LB_Sep(&lb);
		LB_Float(&lb, st.pose.x, 4);             LB_Sep(&lb);
		LB_Float(&lb, st.pose.y, 4);             LB_Sep(&lb);
		LB_Float(&lb, RAD2DEG(st.pose.theta), 2);
		ACK(cmd, detail);
	}
	else if (eq(cmd, "STATS")) {
		comm_stats_t cs;
		sensing_stats_t ss;
		int i;
		Comm_GetStats(&cs);
		Sensing_GetStats(&ss);
		LB_Str(&lb, "tx=");      LB_UInt(&lb, cs.tx_lines);
		LB_Str(&lb, ",drop=");   LB_UInt(&lb, cs.tx_dropped);
		LB_Str(&lb, ",rx=");     LB_UInt(&lb, cs.rx_lines);
		LB_Str(&lb, ",us_bytes=");
		for (i = 0; i < ULTRASONIC_COUNT; ++i) { if (i) LB_Char(&lb, '/'); LB_UInt(&lb, ss.us_bytes[i]); }
		LB_Str(&lb, ",gps_bytes="); LB_UInt(&lb, ss.gps_bytes);
		LB_Str(&lb, ",accel_id=");  LB_UInt(&lb, ss.accel_devid);
		LB_Str(&lb, ",adc_reads="); LB_UInt(&lb, ss.adc_reads);
		LB_Str(&lb, ",ram_log=");   LB_UInt(&lb, Log_RamCount());
		ACK(cmd, detail);
	}
	else if (eq(cmd, "PING")) {
		LB_UInt(&lb, Port_TimeMs());
		ACK("PONG", detail);
	}
	else if (eq(cmd, "MOTOR")) {
		if (!arg_float(ntok, tok, 1, &a) || !arg_float(ntok, tok, 2, &b)) { ERR(cmd, "ARGS"); return; }
		if (!arg_float(ntok, tok, 3, &c)) c = 1000.0f;
		a = clampf(a, -(float)PWM_MAX, (float)PWM_MAX);
		b = clampf(b, -(float)PWM_MAX, (float)PWM_MAX);
		c = clampf(c, 0.0f, 10000.0f);
		if (Control_RequestMotorTest((int16_t)a, (int16_t)b, (uint32_t)c)) ACK(cmd, ""); else ERR(cmd, "RUNNING");
	}
	else if (eq(cmd, "LED")) {
		if (!arg_float(ntok, tok, 1, &a)) { ERR(cmd, "ARGS"); return; }
		if (!arg_float(ntok, tok, 2, &b)) b = 3000.0f;
		Supervisor_LedOverride((uint8_t)clampf(a, 0.0f, 255.0f), (uint32_t)clampf(b, 0.0f, 60000.0f));
		ACK(cmd, "");
	}
	else if (eq(cmd, "HELP")) {
		unsigned i;
		for (i = 0; i < sizeof(kHelp) / sizeof(kHelp[0]); ++i) info(kHelp[i]);
	}
	else {
		ERR(cmd, "UNKNOWN_COMMAND");
	}
}
