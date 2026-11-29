/*
 * =====================================================================================
 *  ARCHIVO      : sim_main.c
 *  DESCRIPCION  : Simulador de PC del robot ROB3D.
 *
 *  Ejecuta el MISMO codigo de control del firmware (compilado para PC) contra un modelo
 *  fisico del robot, respetando los periodos reales de las tareas:
 *        fisica 1 ms   |   Supervisor_Step 20 ms   |   Control_Step 50 ms
 *  Los comandos se leen de un "guion" (archivo de texto) como si llegaran por radio, y
 *  todo lo que el robot "transmite" se guarda en un archivo de registro con el mismo
 *  formato que se obtiene del robot real. Asi los scripts de analisis sirven para ambos.
 *
 *  USO:   ./rover_sim  -s escenarios/comparar_goal.txt  -o sim_log.txt  [-t]
 *           -s  guion de comandos (ver la carpeta escenarios)
 *           -o  archivo de salida (por defecto sim_log.txt)
 *           -t  registrar tambien la pose VERDADERA ($SIMTRUE) para evaluar la odometria
 *
 *  SINTAXIS DEL GUION (una orden por linea):
 *     CUALQUIER COMANDO DEL ROBOT   se inyecta tal cual (START, CTRL PID, SET pid_kp 2 ...)
 *     @place                        el "operador" coloca el robot en el origen (0,0,0)
 *     @wait                         espera a que termine el experimento en curso
 *     @sleep <ms>                   deja pasar tiempo
 *     @sw <0..15>                   cambia los switches     @key <1|2>  presiona KEY0/KEY1
 *     # comentario
 * =====================================================================================
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim_model.h"
#include "rover_config.h"
#include "rover_params.h"
#include "rover_control.h"
#include "rover_supervisor.h"
#include "rover_logger.h"
#include "rover_comm.h"
#include "rover_hw.h"
#include "rover_port.h"
#include "rover_linebuf.h"

extern FILE *g_sim_log;
void SimComm_Inject(const char *cmd);

#define MAX_LINES 2000
static char  *s_script[MAX_LINES];
static int    s_nlines;

static void load_script(const char *path)
{
	char buf[256];
	FILE *f = fopen(path, "r");
	if (!f) { fprintf(stderr, "No se pudo abrir el guion %s\n", path); exit(1); }
	while (fgets(buf, sizeof(buf), f) && s_nlines < MAX_LINES) {
		char *p = buf;
		size_t n;
		while (*p == ' ' || *p == '\t') ++p;
		n = strlen(p);
		while (n > 0 && (p[n - 1] == '\n' || p[n - 1] == '\r' || p[n - 1] == ' ')) p[--n] = '\0';
		if (n == 0 || p[0] == '#') continue;
		s_script[s_nlines++] = strdup(p);
	}
	fclose(f);
}

int main(int argc, char **argv)
{
	const char *script = NULL, *out = "sim_log.txt";
	int log_truth = 0, i, pc = 0, wait_phase = 0;
	uint32_t t_ms = 0, sleep_until = 0, wait_start = 0;
	const uint32_t t_max = 3600u * 1000u;

	for (i = 1; i < argc; ++i) {
		if (!strcmp(argv[i], "-s") && i + 1 < argc) script = argv[++i];
		else if (!strcmp(argv[i], "-o") && i + 1 < argc) out = argv[++i];
		else if (!strcmp(argv[i], "-t")) log_truth = 1;
		else { fprintf(stderr, "uso: %s -s guion.txt [-o salida.txt] [-t]\n", argv[0]); return 1; }
	}
	if (!script) { fprintf(stderr, "Falta el guion (-s)\n"); return 1; }
	load_script(script);
	g_sim_log = fopen(out, "w");
	if (!g_sim_log) { fprintf(stderr, "No se pudo crear %s\n", out); return 1; }

	/* ---- misma secuencia de arranque que main() del firmware ---- */
	Sim_ModelInit();
	Params_LoadDefaults();
	Hw_Init();
	Comm_Init();
	Log_Init();
	Control_Init();
	Supervisor_Init();
	Log_Boot();

	for (t_ms = 0; t_ms < t_max; ++t_ms) {
		/* ---- avanzar el guion ---- */
		while (pc < s_nlines && t_ms >= sleep_until) {
			const char *ln = s_script[pc];
			if (wait_phase) {
				rover_control_status_t st;
				Control_GetStatus(&st);
				if (wait_phase == 1) {                /* esperar a que arranque */
					if (st.state == EXP_RUNNING) wait_phase = 2;
					else if (t_ms - wait_start > 2000u) wait_phase = 0, pc++;
					break;
				}
				if (st.state != EXP_RUNNING) { wait_phase = 0; pc++; continue; }
				break;
			}
			if (!strncmp(ln, "@wait", 5))        { wait_phase = 1; wait_start = t_ms; break; }
			else if (!strncmp(ln, "@sleep", 6))  { sleep_until = t_ms + (uint32_t)atoi(ln + 6); pc++; break; }
			else if (!strncmp(ln, "@place", 6))  { Sim_ResetTruePose(); pc++; }
			else if (!strncmp(ln, "@sw", 3))     { g_sim.switches = (uint8_t)atoi(ln + 3); pc++; }
			else if (!strncmp(ln, "@key", 4))    { g_sim.keys |= (uint8_t)(atoi(ln + 4) == 2 ? HW_KEY1 : HW_KEY0); pc++; }
			else                                 { SimComm_Inject(ln); pc++; sleep_until = t_ms + 1; break; }
		}
		if (pc >= s_nlines && !wait_phase && t_ms >= sleep_until) break;

		/* ---- tareas periodicas (mismos periodos que en FreeRTOS) ---- */
		if (t_ms % SUPERVISOR_PERIOD_MS == 0u) Supervisor_Step();
		if (t_ms % CONTROL_PERIOD_MS == 0u)    Control_Step();
		if (log_truth && (t_ms % 50u) == 0u) {
			char txt[128];
			linebuf_t lb;
			LB_Init(&lb, txt, sizeof(txt));
			LB_Str(&lb, "$SIMTRUE,"); LB_UInt(&lb, t_ms); LB_Sep(&lb);
			LB_Float(&lb, (float)g_sim.x, 4); LB_Sep(&lb);
			LB_Float(&lb, (float)g_sim.y, 4); LB_Sep(&lb);
			LB_Float(&lb, (float)g_sim.th, 4);
			Comm_SendLine(LB_CStr(&lb), lb.len);
		}
		/* ---- fisica ---- */
		Sim_ModelStep(0.001);
	}
	fclose(g_sim_log);
	fprintf(stderr, "Simulacion terminada: %.1f s simulados, registro en %s\n", t_ms / 1000.0, out);
	return 0;
}
