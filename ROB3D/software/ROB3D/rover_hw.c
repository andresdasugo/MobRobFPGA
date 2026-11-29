/*
 * =====================================================================================
 *  ARCHIVO      : rover_hw.c
 *  DESCRIPCION  : Implementacion REAL (Nios II) de la capa de hardware rover_hw.h:
 *                 motores (puente H + PWM), encoders (IP de cuadratura), LEDs, switches
 *                 y pulsadores.
 *
 *  ACCESO A PERIFERICOS:
 *    Cada periferico de Qsys aparece en system.h (generado por el BSP) con su direccion
 *    base: LED_BASE, SW_BASE, KEY_BASE, MOTORES_BASE, PWM1_BASE, PWM2_BASE,
 *    ENCODER_READING_BASE ...  Las macros IORD/IOWR (io.h) leen/escriben registros de 32
 *    bits SIN pasar por la cache de datos (imprescindible para hardware).
 *
 *  Registros del PIO (altera_avalon_pio_regs.h):
 *    offset 0 = DATA  (valor de los pines)       offset 2 = IRQ_MASK (habilita interrupcion)
 *    offset 3 = EDGE_CAP (flancos capturados; cualquier escritura los borra)
 *
 *  Todas las secciones estan protegidas con #ifdef <PERIFERICO>_BASE: si el sistema Qsys
 *  no tiene ese periferico (por ejemplo otro proyecto), el codigo compila igual.
 * =====================================================================================
 */
#include <stdlib.h>
#include "system.h"          /* SIEMPRE antes de io.h: define SYSTEM_BUS_WIDTH y las direcciones */
#include "io.h"
#include "sys/alt_irq.h"
#include "altera_avalon_pio_regs.h"

#include "rover_hw.h"
#include "rover_config.h"

/* ------------------------------------ PULSADORES ---------------------------------- */

/* Eventos de pulsador capturados por la interrupcion y aun no leidos por el supervisor.
 * 'volatile' indica al compilador que puede cambiar "por fuera" (desde la ISR). */
static volatile uint8_t s_key_events = 0;

#ifdef KEY_BASE
/* Rutina de servicio de interrupcion (ISR) de los pulsadores KEY[1:0].
 * El PIO esta configurado para capturar flancos de BAJADA (el boton se presiona = 0 V).
 * Una ISR debe ser MUY corta: solo anota que boton se presiono y borra la captura. */
static void key_isr(void *context, alt_u32 id)
{
	uint32_t edges = IORD_ALTERA_AVALON_PIO_EDGE_CAP(KEY_BASE);
	(void)context;
	(void)id;
	IOWR_ALTERA_AVALON_PIO_EDGE_CAP(KEY_BASE, edges);        /* borrar la captura          */
	s_key_events |= (uint8_t)(edges & (HW_KEY0 | HW_KEY1));
	(void)IORD_ALTERA_AVALON_PIO_EDGE_CAP(KEY_BASE);         /* asegura que la escritura se
	                                                            completo antes de salir      */
}
#endif

uint8_t Hw_KeyEventsGet(void)
{
	uint8_t ev;
	/* leer y borrar con las interrupciones deshabilitadas para no perder un evento */
	alt_irq_context ctx = alt_irq_disable_all();
	ev = s_key_events;
	s_key_events = 0;
	alt_irq_enable_all(ctx);
	return ev;
}

/* -------------------------------------- MOTORES ----------------------------------- */

static uint32_t s_dir_word = MOTOR_ENABLE_BITS;   /* ultimo valor escrito en MOTORES */

/* Bits de sentido (2 bits) para un lado segun el signo del PWM. */
static uint32_t side_dir(int16_t pwm)
{
	if (pwm > 0) return MOTOR_DIR_FORWARD;
	if (pwm < 0) return MOTOR_DIR_BACKWARD;
	return MOTOR_DIR_STOP;
}

void Hw_MotorsSet(int16_t pwm_left, int16_t pwm_right)
{
	uint32_t dir;
	uint32_t duty_l, duty_r;

#if MOTOR_INVERT_LEFT
	pwm_left = (int16_t)-pwm_left;
#endif
#if MOTOR_INVERT_RIGHT
	pwm_right = (int16_t)-pwm_right;
#endif
	if (pwm_left  >  PWM_MAX) pwm_left  =  PWM_MAX;
	if (pwm_left  < -PWM_MAX) pwm_left  = -PWM_MAX;
	if (pwm_right >  PWM_MAX) pwm_right =  PWM_MAX;
	if (pwm_right < -PWM_MAX) pwm_right = -PWM_MAX;

	dir = MOTOR_ENABLE_BITS
	    | (side_dir(pwm_right) << MOTOR_RIGHT_SHIFT)
	    | (side_dir(pwm_left)  << MOTOR_LEFT_SHIFT);
	duty_l = (uint32_t)abs(pwm_left);
	duty_r = (uint32_t)abs(pwm_right);

#if defined(MOTORES_BASE) && defined(PWM1_BASE) && defined(PWM2_BASE)
	/* Si cambia el sentido, primero se pone el PWM a cero para que el puente H nunca
	 * conmute de sentido con el motor energizado (protege transistores y engranajes). */
	if (dir != s_dir_word) {
		IOWR_ALTERA_AVALON_PIO_DATA(PWM1_BASE, 0);
		IOWR_ALTERA_AVALON_PIO_DATA(PWM2_BASE, 0);
		IOWR_ALTERA_AVALON_PIO_DATA(MOTORES_BASE, dir);
	}
	IOWR_ALTERA_AVALON_PIO_DATA(PWM1_BASE, duty_r);   /* PWM1 -> lado DERECHO   */
	IOWR_ALTERA_AVALON_PIO_DATA(PWM2_BASE, duty_l);   /* PWM2 -> lado IZQUIERDO */
#else
	(void)duty_l;
	(void)duty_r;
#endif
	s_dir_word = dir;
}

void Hw_MotorsStop(void)
{
	Hw_MotorsSet(0, 0);
}

/* -------------------------------------- ENCODERS ---------------------------------- */

#ifdef ENCODER_READING_BASE
/* Suma dos lecturas de 8 bits con signo, saturando. */
static int8_t add_sat8(int8_t a, int8_t b)
{
	int s = (int)a + (int)b;
	if (s > 127) s = 127;
	if (s < -128) s = -128;
	return (int8_t)s;
}
#endif

void Hw_EncodersRead(rover_encoders_raw_t *raw)
{
#ifdef ENCODER_READING_BASE
	/* Registro de 32 bits: [31:24]=L1 [23:16]=L2 [15:8]=R1 [7:0]=R2 (8 bits con signo) */
	uint32_t v = IORD(ENCODER_READING_BASE, 0);
	raw->l1 = (int8_t)((v >> 24) & 0xFFu);
	raw->l2 = (int8_t)((v >> 16) & 0xFFu);
	raw->r1 = (int8_t)((v >>  8) & 0xFFu);
	raw->r2 = (int8_t)( v        & 0xFFu);
#if ENCODER_DOUBLE_READ
	{
		/* Segunda lectura separada por unos ciclos (la senal read_n debe volver a '1'
		 * entre lecturas para que la maquina de estados del IP las vea como dos). */
		volatile int i;
		uint32_t v2;
		for (i = 0; i < 8; ++i) { }
		v2 = IORD(ENCODER_READING_BASE, 0);
		raw->l1 = add_sat8(raw->l1, (int8_t)((v2 >> 24) & 0xFFu));
		raw->l2 = add_sat8(raw->l2, (int8_t)((v2 >> 16) & 0xFFu));
		raw->r1 = add_sat8(raw->r1, (int8_t)((v2 >>  8) & 0xFFu));
		raw->r2 = add_sat8(raw->r2, (int8_t)( v2        & 0xFFu));
	}
#endif
#else
	raw->l1 = raw->l2 = raw->r1 = raw->r2 = 0;
#endif
}

/* ------------------------------------ LEDs / SW ----------------------------------- */

void Hw_LedsWrite(uint8_t value)
{
#ifdef LED_BASE
	IOWR_ALTERA_AVALON_PIO_DATA(LED_BASE, value);
#else
	(void)value;
#endif
}

uint8_t Hw_SwitchesRead(void)
{
#ifdef SW_BASE
	return (uint8_t)(IORD_ALTERA_AVALON_PIO_DATA(SW_BASE) & 0x0Fu);
#else
	return 0;
#endif
}

/* ------------------------------------ INICIO -------------------------------------- */

void Hw_Init(void)
{
	rover_encoders_raw_t dummy;

	/* Motores detenidos (se fuerza la escritura del registro de sentido) */
	s_dir_word = 0xFFFFFFFFu;
	Hw_MotorsStop();
	Hw_LedsWrite(0);

	/* Vaciar los contadores de encoder (acumularon pulsos desde el reset de la FPGA).
	 * Se lee dos veces por el retardo de un registro del IP. */
	Hw_EncodersRead(&dummy);
	Hw_EncodersRead(&dummy);

#ifdef KEY_BASE
	/* Pulsadores: borrar capturas previas, habilitar interrupcion de KEY0 y KEY1 y
	 * registrar la ISR. La version de alt_irq_register del port de FreeRTOS NO habilita
	 * las interrupciones globales: eso ocurre al arrancar el planificador. */
	IOWR_ALTERA_AVALON_PIO_EDGE_CAP(KEY_BASE, 0);
	IOWR_ALTERA_AVALON_PIO_IRQ_MASK(KEY_BASE, HW_KEY0 | HW_KEY1);
	alt_irq_register(KEY_IRQ, NULL, key_isr);
#endif
}
