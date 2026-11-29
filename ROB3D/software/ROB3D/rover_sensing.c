/*
 * =====================================================================================
 *  ARCHIVO      : rover_sensing.c
 *  DESCRIPCION  : Implementacion REAL (Nios II + FreeRTOS) del modulo de sensado.
 *
 *  ESQUEMA:
 *
 *    UART DISTx / GPS --(interrupcion RX)--> buffer circular (128 B) --+
 *                                                                       |  RoverTaskSensing
 *    ADXL345 (SPI) ---------------------------------------------------- +-> (cada 10 ms)
 *    ADC128S022 (8 canales) ------------------------------------------- +   parsers + filtros
 *                                                                       v
 *                                                      s_snapshot (foto protegida)
 *                                                                       |
 *                                              Sensing_GetSnapshot() -> control, supervisor
 *
 *  POR QUE BUFFERS CIRCULARES: la UART de Altera solo guarda UN caracter. A 9600 baudios
 *  llega uno cada 1.04 ms; si no se lee a tiempo se pierde (error de "overrun"). La ISR
 *  lo copia de inmediato a un buffer y la tarea lo procesa con calma.
 *
 *  CORRECCIONES respecto al codigo original:
 *    - isrdistX() usaba 'buffer' y 'puntero' locales NO estaticos: se perdian entre
 *      interrupciones, por lo que la lectura nunca podia funcionar. Ahora el estado del
 *      parser es persistente (rover_parsers.c) y una sola ISR sirve a las 9 UART.
 *    - InstallUltrasonicInterrupts() nunca se llamaba y la tarea de sensado estaba
 *      comentada en main(). Ahora todo se inicializa en Sensing_Init().
 *    - Se agregaron el acelerometro, el ADC y el GPS, que estaban en el hardware pero no
 *      tenian software.
 * =====================================================================================
 */
#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "system.h"
#include "io.h"
#include "sys/alt_irq.h"
#include "altera_avalon_uart_regs.h"
#if defined(ACELEROMETRO_SPI_NAME)
#include "altera_up_avalon_accelerometer_spi.h"
#endif
#if defined(ADC_DE0_NAME)
#include "altera_up_avalon_de0_nano_adc.h"
#endif

#include "rover_sensing.h"
#include "rover_parsers.h"
#include "rover_params.h"
#include "rover_port.h"
#include "rover_math.h"
#include "rover_task.h"

/* Bit "transmit break" del registro de control de la UART de Altera: mantiene TXD en 0.
 * Se usa para DETENER un sensor MaxBotix (su pin RX en bajo detiene las mediciones). */
#define UART_CONTROL_TRBK_MSK   (0x200u)
#define UART_RING_SIZE          128u         /* potencia de 2 */
#define UART_ERR_MASK           (ALTERA_AVALON_UART_STATUS_PE_MSK | ALTERA_AVALON_UART_STATUS_FE_MSK | \
                                 ALTERA_AVALON_UART_STATUS_BRK_MSK | ALTERA_AVALON_UART_STATUS_ROE_MSK)

/* ------------------------------ BUFFER CIRCULAR ------------------------------------ */
typedef struct {
	uint32_t          base;                     /* direccion de la UART                 */
	volatile uint32_t head;                     /* lo escribe solo la ISR               */
	volatile uint32_t tail;                     /* lo escribe solo la tarea             */
	uint8_t           buf[UART_RING_SIZE];
	volatile uint32_t bytes, errors, overflows;
	bool              present;
} uart_ring_t;

/* ISR comun a todas las UART de sensores. 'context' apunta al buffer de esa UART. */
static void uart_rx_isr(void *context, alt_u32 id)
{
	uart_ring_t *r = (uart_ring_t *)context;
	uint32_t status = IORD_ALTERA_AVALON_UART_STATUS(r->base);
	(void)id;
	if (status & ALTERA_AVALON_UART_STATUS_RRDY_MSK) {
		uint8_t  c    = (uint8_t)IORD_ALTERA_AVALON_UART_RXDATA(r->base);  /* borra RRDY */
		uint32_t next = (r->head + 1u) & (UART_RING_SIZE - 1u);
		if (next != r->tail) {
			r->buf[r->head] = c;
			r->head = next;
		} else {
			r->overflows++;                    /* la tarea no alcanzo a vaciar el buffer */
		}
		r->bytes++;
	}
	if (status & UART_ERR_MASK) {
		r->errors++;
		IOWR_ALTERA_AVALON_UART_STATUS(r->base, 0);   /* cualquier escritura borra errores */
	}
}

static void uart_ring_init(uart_ring_t *r, uint32_t base, uint32_t irq)
{
	memset(r, 0, sizeof(*r));
	r->base = base;
	r->present = true;
	IOWR_ALTERA_AVALON_UART_CONTROL(base, 0);           /* sin interrupciones mientras tanto */
	IOWR_ALTERA_AVALON_UART_STATUS(base, 0);
	(void)IORD_ALTERA_AVALON_UART_RXDATA(base);         /* descartar caracter pendiente      */
	alt_irq_register(irq, r, uart_rx_isr);
	IOWR_ALTERA_AVALON_UART_CONTROL(base, ALTERA_AVALON_UART_CONTROL_RRDY_MSK);
}

/* Saca un byte del buffer. Devuelve false si esta vacio. */
static bool uart_ring_get(uart_ring_t *r, uint8_t *c)
{
	uint32_t t = r->tail;
	if (!r->present || t == r->head) return false;
	*c = r->buf[t];
	r->tail = (t + 1u) & (UART_RING_SIZE - 1u);
	return true;
}

/* ----------------------------------- ESTADO ---------------------------------------- */
static uart_ring_t        s_us_ring[ULTRASONIC_COUNT];
static maxbotix_parser_t  s_us_parser[ULTRASONIC_COUNT];
static uart_ring_t        s_gps_ring;
static nmea_parser_t      s_nmea;
static rover_sensors_t    s_work;        /* lo modifica SOLO la tarea de sensado       */
static rover_sensors_t    s_snapshot;    /* copia publica, protegida por seccion critica */
static sensing_stats_t    s_stats;
static uint32_t           s_last_bump_ms;  /* instante del ultimo golpe detectado     */
#define BUMP_HOLD_MS 200u                  /* la bandera 'bump' se mantiene este tiempo */

#if defined(ACELEROMETRO_SPI_NAME)
static alt_up_accelerometer_spi_dev *s_accel = NULL;
#endif
#if defined(ADC_DE0_NAME)
static alt_up_de0_nano_adc_dev      *s_adc   = NULL;
#endif

/* Tablas con las direcciones e IRQ de las 8 UART de ultrasonido (de system.h) */
#if defined(DIST1_BASE) && defined(DIST8_BASE)
static const uint32_t kUsBase[ULTRASONIC_COUNT] = {
	DIST1_BASE, DIST2_BASE, DIST3_BASE, DIST4_BASE, DIST5_BASE, DIST6_BASE, DIST7_BASE, DIST8_BASE };
static const uint32_t kUsIrq[ULTRASONIC_COUNT] = {
	DIST1_IRQ, DIST2_IRQ, DIST3_IRQ, DIST4_IRQ, DIST5_IRQ, DIST6_IRQ, DIST7_IRQ, DIST8_IRQ };
#define HAVE_ULTRASONIC 1
#else
#define HAVE_ULTRASONIC 0
#endif

/* ---------------------------------- ACELEROMETRO ----------------------------------- */
/* Registros del ADXL345 */
#define ADXL345_DEVID        0x00u   /* identificador, debe leer 0xE5                      */
#define ADXL345_BW_RATE      0x2Cu   /* 0x0A = 100 Hz                                       */
#define ADXL345_POWER_CTL    0x2Du   /* 0x08 = modo medicion                                */
#define ADXL345_DATA_FORMAT  0x31u   /* 0x08 = resolucion completa, +-2 g (3.9 mg/LSB)      */

static void accel_init(void)
{
#if ROVER_ENABLE_ACCEL && defined(ACELEROMETRO_SPI_NAME)
	alt_u8 id = 0;
	s_accel = alt_up_accelerometer_spi_open_dev(ACELEROMETRO_SPI_NAME);
	if (s_accel != NULL) {
		(void)alt_up_accelerometer_spi_read(s_accel, ADXL345_DEVID, &id);
		s_stats.accel_devid = id;
		(void)alt_up_accelerometer_spi_write(s_accel, ADXL345_DATA_FORMAT, 0x08);
		(void)alt_up_accelerometer_spi_write(s_accel, ADXL345_BW_RATE, 0x0A);
		(void)alt_up_accelerometer_spi_write(s_accel, ADXL345_POWER_CTL, 0x08);
		s_work.accel_ok = (id == 0xE5u);
	}
#endif
}

static void accel_read(uint32_t now)
{
#if ROVER_ENABLE_ACCEL && defined(ACELEROMETRO_SPI_NAME)
	alt_32 x = 0, y = 0, z = 0;
	float ax, ay, az, a_xy;
	if (s_accel == NULL || !s_work.accel_ok) return;
	(void)alt_up_accelerometer_spi_read_x_axis(s_accel, &x);
	(void)alt_up_accelerometer_spi_read_y_axis(s_accel, &y);
	(void)alt_up_accelerometer_spi_read_z_axis(s_accel, &z);
	s_stats.accel_reads++;
	ax = (float)x * ACCEL_MG_PER_LSB / 1000.0f;   /* cuentas -> g */
	ay = (float)y * ACCEL_MG_PER_LSB / 1000.0f;
	az = (float)z * ACCEL_MG_PER_LSB / 1000.0f;

	/* deteccion de golpes con el valor SIN filtrar (el filtro lo suavizaria) */
	a_xy = sqrtf((ax - s_work.ax_g) * (ax - s_work.ax_g) + (ay - s_work.ay_g) * (ay - s_work.ay_g));
	if (a_xy > g_params.bump_g) s_last_bump_ms = (now != 0u) ? now : 1u;

	s_work.ax_g = lpf(s_work.ax_g, ax, ACCEL_LPF_ALPHA);
	s_work.ay_g = lpf(s_work.ay_g, ay, ACCEL_LPF_ALPHA);
	s_work.az_g = lpf(s_work.az_g, az, ACCEL_LPF_ALPHA);
	/* inclinacion a partir de la gravedad (robot quieto o a velocidad constante) */
	s_work.pitch_rad = atan2f(-s_work.ax_g, sqrtf(s_work.ay_g * s_work.ay_g + s_work.az_g * s_work.az_g));
	s_work.roll_rad  = atan2f(s_work.ay_g, s_work.az_g);
#else
	(void)now;
#endif
}

/* -------------------------------------- ADC ---------------------------------------- */

static void adc_init(void)
{
#if ROVER_ENABLE_ADC && defined(ADC_DE0_NAME)
	s_adc = alt_up_de0_nano_adc_open_dev(ADC_DE0_NAME);
	if (s_adc != NULL) {
		alt_up_de0_nano_adc_auto_enable(s_adc);   /* conversion continua de los 8 canales */
		s_work.adc_ok = true;
	}
#endif
}

static void adc_read(void)
{
#if ROVER_ENABLE_ADC && defined(ADC_DE0_NAME)
	unsigned ch;
	float v_bat, v_il, v_ir;
	if (s_adc == NULL) return;
	for (ch = 0; ch < ADC_CHANNELS; ++ch) {
		s_work.adc_raw[ch] = (uint16_t)(alt_up_de0_nano_adc_read(s_adc, ch) & 0x0FFFu);
	}
	s_stats.adc_reads++;
	/* cuentas -> voltios -> magnitudes fisicas (ver ADC_* en rover_config.h) */
	v_bat = (float)s_work.adc_raw[ADC_CH_BATTERY]       * (ADC_VREF_V / ADC_FULL_SCALE);
	v_il  = (float)s_work.adc_raw[ADC_CH_CURRENT_LEFT]  * (ADC_VREF_V / ADC_FULL_SCALE);
	v_ir  = (float)s_work.adc_raw[ADC_CH_CURRENT_RIGHT] * (ADC_VREF_V / ADC_FULL_SCALE);
	s_work.vbat_v    = lpf(s_work.vbat_v, v_bat * ADC_VBAT_DIVIDER, 0.2f);
	s_work.i_left_a  = (v_il - ADC_CURRENT_OFFSET_V) / ADC_CURRENT_V_PER_A;
	s_work.i_right_a = (v_ir - ADC_CURRENT_OFFSET_V) / ADC_CURRENT_V_PER_A;
#endif
}

/* ----------------------------------- ULTRASONIDO ----------------------------------- */

/* Modo secuencial: solo el grupo activo mide; el resto tiene TXD en 0 (break).
 * Grupo g = sensores g y g+4 (opuestos entre si, no se interfieren). */
static void us_select_group(uint32_t group)
{
#if HAVE_ULTRASONIC && ULTRASONIC_SEQUENTIAL
	int i;
	for (i = 0; i < ULTRASONIC_COUNT; ++i) {
		uint32_t ctrl = ALTERA_AVALON_UART_CONTROL_RRDY_MSK;
		if ((uint32_t)(i % 4) != group) ctrl |= UART_CONTROL_TRBK_MSK;
		IOWR_ALTERA_AVALON_UART_CONTROL(kUsBase[i], ctrl);
	}
#else
	(void)group;
#endif
}

static void us_process(uint32_t now)
{
#if HAVE_ULTRASONIC && ROVER_ENABLE_ULTRASONIC
	int i;
	uint8_t c, valid = 0;
	uint16_t mm;
	for (i = 0; i < ULTRASONIC_COUNT; ++i) {
		while (uart_ring_get(&s_us_ring[i], &c)) {
			if (MaxBotix_Feed(&s_us_parser[i], c, &mm)) {
				s_work.us_mm[i] = mm;
				s_work.us_last_ms[i] = now;
				s_work.us_frames++;
			}
		}
		/* valida = reciente y con objeto dentro del alcance */
		if ((s_work.us_last_ms[i] != 0u) && ((now - s_work.us_last_ms[i]) < ULTRASONIC_TIMEOUT_MS)
		    && (s_work.us_mm[i] < ULTRASONIC_MAX_MM)) {
			valid |= (uint8_t)(1u << i);
		}
		s_stats.us_bytes[i]  = s_us_ring[i].bytes;
		s_stats.us_errors[i] = s_us_ring[i].errors;
	}
	s_work.us_valid_mask = valid;
#else
	(void)now;
#endif
}

/* -------------------------------------- GPS ---------------------------------------- */

static void gps_process(uint32_t now)
{
#if ROVER_ENABLE_GPS && defined(GPS_BASE)
	uint8_t c;
	while (uart_ring_get(&s_gps_ring, &c)) {
		if (Nmea_Feed(&s_nmea, c, &s_work.gps)) {
			s_work.gps.last_ms = now;
		}
	}
	s_stats.gps_bytes  = s_gps_ring.bytes;
	s_stats.gps_errors = s_gps_ring.errors;
	/* sin sentencias por 3 s -> sin fix */
	if (s_work.gps.last_ms != 0u && (now - s_work.gps.last_ms) > 3000u) s_work.gps.fix = 0;
#else
	(void)now;
#endif
}

/* ---------------------------------- API PUBLICA ------------------------------------ */

void Sensing_Init(void)
{
	int i;
	memset(&s_work, 0, sizeof(s_work));
	memset(&s_snapshot, 0, sizeof(s_snapshot));
	memset(&s_stats, 0, sizeof(s_stats));
	memset(&s_gps_ring, 0, sizeof(s_gps_ring));
	s_last_bump_ms = 0;

	for (i = 0; i < ULTRASONIC_COUNT; ++i) {
		MaxBotix_Reset(&s_us_parser[i]);
		memset(&s_us_ring[i], 0, sizeof(s_us_ring[i]));
#if HAVE_ULTRASONIC && ROVER_ENABLE_ULTRASONIC
		uart_ring_init(&s_us_ring[i], kUsBase[i], kUsIrq[i]);
#endif
	}
	us_select_group(0);

	Nmea_Reset(&s_nmea);
#if ROVER_ENABLE_GPS && defined(GPS_BASE)
	uart_ring_init(&s_gps_ring, GPS_BASE, GPS_IRQ);
#endif

	accel_init();
	adc_init();
	s_snapshot = s_work;
}

void Sensing_GetSnapshot(rover_sensors_t *out)
{
	Port_EnterCritical();
	*out = s_snapshot;
	Port_ExitCritical();
}

void Sensing_GetStats(sensing_stats_t *st)
{
	Port_EnterCritical();
	*st = s_stats;
	Port_ExitCritical();
}

/* Tarea de sensado: periodo SENSING_PERIOD_MS (10 ms), prioridad media. */
void RoverTaskSensing(void *pvParameters)
{
	TickType_t last_wake = xTaskGetTickCount();
	uint32_t   iter = 0, group = 0, group_t0 = Port_TimeMs();
	const uint32_t accel_div = (ACCEL_PERIOD_MS / SENSING_PERIOD_MS) ? (ACCEL_PERIOD_MS / SENSING_PERIOD_MS) : 1u;
	const uint32_t adc_div   = (ADC_PERIOD_MS / SENSING_PERIOD_MS)   ? (ADC_PERIOD_MS / SENSING_PERIOD_MS)   : 1u;
	(void)pvParameters;

	for (;;) {
		uint32_t now = Port_TimeMs();

		us_process(now);
		gps_process(now);
		if ((iter % accel_div) == 0u) accel_read(now);
		if ((iter % adc_div) == 0u)   adc_read();

		/* modo secuencial de ultrasonidos: cambiar de grupo cada ULTRASONIC_SLOT_MS */
		if (ULTRASONIC_SEQUENTIAL && (now - group_t0) >= ULTRASONIC_SLOT_MS) {
			group = (group + 1u) % 4u;
			group_t0 = now;
			us_select_group(group);
		}

		/* publicar la foto */
		s_work.t_ms = now;
		s_work.bump = (s_last_bump_ms != 0u) && ((now - s_last_bump_ms) < BUMP_HOLD_MS);
		Port_EnterCritical();
		s_snapshot = s_work;
		Port_ExitCritical();

		iter++;
		vTaskDelayUntil(&last_wake, TASK_MS_2_TICKS(SENSING_PERIOD_MS));
	}
}
