/*
 * =====================================================================================
 *  ARCHIVO      : unit_tests.c
 *  DESCRIPCION  : Pruebas unitarias de los modulos PORTABLES del firmware (se ejecutan en el
 *                 PC con "make test"). Cada prueba imprime OK/FALLO; el programa devuelve
 *                 un codigo distinto de cero si alguna falla.
 * =====================================================================================
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "rover_config.h"
#include "rover_math.h"
#include "rover_linebuf.h"
#include "rover_parsers.h"
#include "rover_pid.h"
#include "rover_params.h"
#include "rover_odometry.h"
#include "rover_wheel_control.h"
#include "rover_pose_controller.h"
#include "rover_mission.h"
#include "rover_control.h"
#include "rover_supervisor.h"
#include "rover_logger.h"
#include "rover_comm.h"
#include "sim_model.h"

extern FILE *g_sim_log;
static int s_fail = 0, s_total = 0;

#define CHECK(cond, name) do { s_total++; if (cond) printf("  OK    %s\n", name); \
	else { s_fail++; printf("  FALLO %s  (%s:%d)\n", name, __FILE__, __LINE__); } } while (0)
#define NEAR(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

static void test_linebuf(void)
{
	char b[64]; linebuf_t lb;
	printf("[linebuf]\n");
	LB_Init(&lb, b, sizeof(b)); LB_Float(&lb, 3.14159f, 3); CHECK(!strcmp(b, "3.142"), "LB_Float redondeo");
	LB_Init(&lb, b, sizeof(b)); LB_Float(&lb, -0.0004f, 3); CHECK(!strcmp(b, "0.000"), "LB_Float sin -0");
	LB_Init(&lb, b, sizeof(b)); LB_Float(&lb, -12.5f, 1);   CHECK(!strcmp(b, "-12.5"), "LB_Float negativo");
	LB_Init(&lb, b, sizeof(b)); LB_Int(&lb, -2147483647 - 1); CHECK(!strcmp(b, "-2147483648"), "LB_Int INT32_MIN");
	LB_Init(&lb, b, sizeof(b)); LB_Double(&lb, -73.1234567, 7); CHECK(!strcmp(b, "-73.1234567"), "LB_Double 7 decimales");
	LB_Init(&lb, b, 6); LB_Str(&lb, "abcdefgh"); CHECK(lb.overflow && !strcmp(b, "abcde"), "LB proteccion desborde");
}

static void test_math(void)
{
	printf("[math]\n");
	CHECK(NEAR(wrap_angle(3.0f * ROVER_PI / 2.0f), -ROVER_PI / 2.0f, 1e-5), "wrap 270 -> -90");
	CHECK(NEAR(wrap_angle(-ROVER_PI), ROVER_PI, 1e-5), "wrap -pi -> pi");
	CHECK(NEAR(rate_limit(0.0f, 10.0f, 1.0f), 1.0f, 1e-6), "rate_limit");
	CHECK(NEAR(sincf(0.0f), 1.0f, 1e-6), "sinc(0) = 1");
}

static void test_parsers(void)
{
	maxbotix_parser_t mb; nmea_parser_t np; rover_gps_t gps; uint16_t mm = 0; bool got = false;
	const char *frame = "xxR1234\rR56";
	const char *nmea = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
	const char *bad  = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n";
	float f; size_t i;
	printf("[parsers]\n");
	MaxBotix_Reset(&mb);
	for (i = 0; i < strlen(frame); ++i) if (MaxBotix_Feed(&mb, (uint8_t)frame[i], &mm)) got = true;
	CHECK(got && mm == 1234, "MaxBotix R1234");
	memset(&gps, 0, sizeof(gps)); Nmea_Reset(&np); got = false;
	for (i = 0; i < strlen(nmea); ++i) if (Nmea_Feed(&np, (uint8_t)nmea[i], &gps)) got = true;
	CHECK(got && gps.fix == 1 && gps.satellites == 8, "NMEA GGA fix/sats");
	CHECK(NEAR(gps.lat_deg, 48.1173, 1e-4) && NEAR(gps.lon_deg, 11.516667, 1e-5), "NMEA GGA lat/lon");
	memset(&gps, 0, sizeof(gps)); Nmea_Reset(&np); got = false;
	for (i = 0; i < strlen(bad); ++i) if (Nmea_Feed(&np, (uint8_t)bad[i], &gps)) got = true;
	CHECK(!got && np.checksum_errors == 1, "NMEA rechaza checksum malo");
	CHECK(Parse_Float("-1.25e2", &f) && NEAR(f, -125.0, 1e-4), "Parse_Float exponente");
	CHECK(!Parse_Float("abc", &f), "Parse_Float rechaza texto");
}

static void test_pid(void)
{
	rover_pid_t pid; rover_pid_gains_t g = { 2.0f, 1.0f, 0.0f, 0.0f, -1.0f, 1.0f };
	float u = 0; int k;
	printf("[pid]\n");
	PID_Reset(&pid);
	u = PID_Update(&pid, &g, 0.1f, 0.05f);
	CHECK(NEAR(u, 0.2f + 0.005f, 1e-5), "PID P + I trapezoidal");
	for (k = 0; k < 1000; ++k) u = PID_Update(&pid, &g, 10.0f, 0.05f);
	CHECK(NEAR(u, 1.0f, 1e-6) && pid.integrator <= 1e-6f, "PID saturacion + anti-windup");
}

static void test_odometry_kinematics(void)
{
	rover_odometry_t od; rover_pose_t o = { 0, 0, 0 }; rover_encoders_raw_t r; int k;
	rover_velocities_t cmd; rover_lr_t ref; float tpm;
	printf("[odometria / cinematica]\n");
	Params_LoadDefaults();
	tpm = g_params.ticks_rev / (2.0f * ROVER_PI * g_params.wheel_radius);   /* pulsos por metro */
	Odometry_Reset(&od, &o);
	/* 1 metro en linea recta: 20 periodos con pulsos iguales a ambos lados */
	memset(&r, 0, sizeof(r));
	r.l2 = (int8_t)(-lroundf(tpm / 20.0f)); r.r2 = (int8_t)lroundf(tpm / 20.0f);
	for (k = 0; k < 20; ++k) Odometry_Update(&od, &r, 0.05f);
	CHECK(NEAR(od.pose.x, 1.0f, 0.02f) && NEAR(od.pose.y, 0.0f, 1e-4) && NEAR(od.pose.theta, 0.0f, 1e-4),
	      "odometria: recta de 1 m (signo izquierdo invertido)");
	/* giro en el sitio de 90 grados: cada oruga recorre (pi/2)*L/2 */
	Odometry_Reset(&od, &o);
	{
		float arc = 0.5f * ROVER_PI * g_params.track_eff / 2.0f;
		int ticks = (int)lroundf(arc * tpm / 10.0f);
		r.l2 = (int8_t)ticks; r.r2 = (int8_t)ticks;   /* izq hacia atras (signo -1 -> -), der adelante */
		for (k = 0; k < 10; ++k) Odometry_Update(&od, &r, 0.05f);
	}
	CHECK(NEAR(od.pose.theta, ROVER_PI / 2.0f, 0.03f) && NEAR(od.pose.x, 0.0f, 1e-3), "odometria: giro 90 grados");
	cmd.v = 0.2f; cmd.w = 0.0f; WheelCtrl_InverseKinematics(&cmd, &ref);
	CHECK(NEAR(ref.left, 0.2f, 1e-6) && NEAR(ref.right, 0.2f, 1e-6), "cinematica inversa recta");
	cmd.v = 0.0f; cmd.w = 1.0f; WheelCtrl_InverseKinematics(&cmd, &ref);
	CHECK(NEAR(ref.right, g_params.track_eff / 2, 1e-6) && NEAR(ref.left, -g_params.track_eff / 2, 1e-6), "cinematica inversa giro");
	cmd.v = 1.0f; cmd.w = 0.0f;
	CHECK(WheelCtrl_InverseKinematics(&cmd, &ref) && NEAR(ref.left, g_params.wh_vmax, 1e-6), "escalado por wh_vmax");
}

static void test_controllers_direction(void)
{
	/* Todos los controladores deben girar hacia la izquierda (w > 0) si el objetivo esta a la izquierda */
	rover_pose_t p = { 0, 0, 0 }; rover_goal_t g = { 0.0f, 1.0f, ROVER_PI / 2, true, 0.04f };
	rover_pose_ctrl_t pc; rover_velocities_t o; rover_pose_errors_t e; int id;
	char name[64];
	printf("[controladores]\n");
	for (id = 0; id < CTRL_COUNT; ++id) {
		PoseCtrl_Init(&pc, (rover_controller_id_t)id);
		PoseCtrl_Run(&pc, &p, &g, 0.05f, &o, &e);
		snprintf(name, sizeof(name), "%s gira hacia el objetivo (w>0)", PoseCtrl_Name((rover_controller_id_t)id));
		CHECK(o.w > 0.0f && fabsf(o.v) <= g_params.v_max + 1e-6f && fabsf(o.w) <= g_params.w_max + 1e-6f, name);
	}
	CHECK(PoseCtrl_FromString("lyap") == CTRL_LYAPUNOV && PoseCtrl_FromString("4") == CTRL_FUZZY, "nombres de controladores");
}

static void test_params_commands(void)
{
	float v;
	printf("[parametros / comandos]\n");
	CHECK(Params_Set("PID_KP", 3.5f, &v) && NEAR(g_params.pid_kp, 3.5f, 1e-6), "SET sin distinguir mayusculas");
	CHECK(Params_Set("v_max", 99.0f, &v) && NEAR(v, 2.0f, 1e-6), "SET recorta al maximo");
	CHECK(!Params_Set("no_existe", 1.0f, &v), "SET parametro inexistente");
	Params_LoadDefaults();
	Commands_Execute("ctrl smc");
	{ rover_control_status_t st; Control_GetStatus(&st); CHECK(st.ctrl == CTRL_SMC, "comando CTRL smc"); }
	Commands_Execute("GOAL 2 -1 45");
	CHECK(NEAR(g_params.goal_x, 2.0f, 1e-6) && NEAR(g_params.goal_y, -1.0f, 1e-6) && NEAR(g_params.goal_th_deg, 45.0f, 1e-6), "comando GOAL");
}

int main(void)
{
	g_sim_log = fopen("/dev/null", "w");
	Sim_ModelInit();
	Params_LoadDefaults();
	Comm_Init();
	Log_Init();
	Control_Init();
	test_linebuf();
	test_math();
	test_parsers();
	test_pid();
	test_odometry_kinematics();
	test_controllers_direction();
	test_params_commands();
	printf("\n%d pruebas, %d fallos\n", s_total, s_fail);
	return s_fail ? 1 : 0;
}
