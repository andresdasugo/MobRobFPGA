/*
 * =====================================================================================
 *  ARCHIVO      : rover_comm.c
 *  DESCRIPCION  : Implementacion REAL (FreeRTOS + HAL) de las comunicaciones por XBee.
 *
 *     Comm_SendLine()  --copia-->  [ cola TX: 48 lineas de 300 B ]  --> RoverTaskComm --> UART XBEE
 *     Commands_Execute <--------  [ cola RX: 8 lineas de 128 B  ]  <-- RoverTaskComm <-- UART XBEE
 *
 *  CORRECCIONES respecto a la version 1.x:
 *    - Las colas y el mutex se creaban DENTRO de la tarea de comunicaciones, que tiene
 *      prioridad baja; la tarea de control (prioridad alta) arrancaba antes e intentaba usar
 *      una cola NULL. Ahora Comm_Init() se llama en main() antes del planificador.
 *    - Se usaba malloc/free desde varias tareas; en este BSP malloc NO esta protegido para
 *      FreeRTOS (posible corrupcion de memoria). Ahora las colas copian las lineas por valor.
 *    - El mutex alrededor de la cola era innecesario (las colas de FreeRTOS ya son seguras).
 *    - La escritura en la UART bloqueaba la tarea; ahora es no bloqueante con escritura
 *      parcial, y el terminador de linea es configurable (COMM_LINE_TERMINATOR).
 *    - Se acepta '\r', '\n' o "\0\r" como fin de comando recibido.
 *
 *  NOTA SOBRE printf: en la configuracion Release se define DO_NOT_USE_JTAG_UART y
 *  FreeRTOSConfig.h convierte printf en nada (la JTAG-UART interferia con el XBee). Por eso
 *  todo lo que se quiera ver debe enviarse con Comm_SendLine / Log_Event.
 * =====================================================================================
 */
#include <string.h>
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "system.h"
#include "rover_comm.h"
#include "rover_config.h"
#include "rover_task.h"

#ifndef XBEE_NAME
#define XBEE_NAME "/dev/XBEE"
#endif

/* Elemento de la cola de transmision (se copia completo dentro de la cola). */
typedef struct {
	uint16_t len;
	char     data[COMM_LINE_MAX];
} tx_line_t;

/* Elemento de la cola de recepcion. */
typedef struct {
	uint16_t len;
	char     data[COMM_RX_LINE_MAX];
} rx_line_t;

static QueueHandle_t s_tx_queue = NULL;
static QueueHandle_t s_rx_queue = NULL;
static comm_stats_t  s_stats;

/* ------------------------------------- API ----------------------------------------- */

void Comm_Init(void)
{
	memset(&s_stats, 0, sizeof(s_stats));
	s_tx_queue = xQueueCreate(COMM_TX_QUEUE_LEN, sizeof(tx_line_t));
	s_rx_queue = xQueueCreate(COMM_RX_QUEUE_LEN, sizeof(rx_line_t));
}

bool Comm_SendLine(const char *line, uint16_t len)
{
	/* 'static' + seccion critica no es necesario: cada llamada usa su propia copia en la
	 * pila. tx_line_t ocupa ~300 B, por eso las tareas tienen pilas holgadas. */
	tx_line_t item;
	if (s_tx_queue == NULL || line == NULL) return false;
	if (len == 0u) len = (uint16_t)strlen(line);
	if (len > COMM_LINE_MAX) len = COMM_LINE_MAX;
	item.len = len;
	memcpy(item.data, line, len);
	if (xQueueSend(s_tx_queue, &item, 0) != pdTRUE) {
		s_stats.tx_dropped++;
		return false;
	}
	s_stats.tx_lines++;
	return true;
}

uint16_t Comm_ReceiveLine(char *buf, uint16_t size)
{
	rx_line_t item;
	uint16_t n;
	if (s_rx_queue == NULL || size == 0u) return 0;
	if (xQueueReceive(s_rx_queue, &item, 0) != pdTRUE) return 0;
	n = (item.len < (uint16_t)(size - 1u)) ? item.len : (uint16_t)(size - 1u);
	memcpy(buf, item.data, n);
	buf[n] = '\0';
	return n;
}

uint16_t Comm_TxFree(void)
{
	return (s_tx_queue != NULL) ? (uint16_t)uxQueueSpacesAvailable(s_tx_queue) : 0u;
}

void Comm_GetStats(comm_stats_t *st)
{
	*st = s_stats;
}

/* ------------------------------------ TAREA ---------------------------------------- */

void RoverTaskComm(void *pvParameters)
{
	static tx_line_t tx;                    /* linea en transmision (static: fuera de la pila) */
	static rx_line_t rx;                    /* linea en recepcion                              */
	static const char kTerm[] = COMM_LINE_TERMINATOR;
	const uint16_t term_len = (uint16_t)(sizeof(kTerm) - 1u);
	TickType_t last_wake = xTaskGetTickCount();
	uint16_t tx_total = 0, tx_sent = 0;     /* bytes de la linea actual y ya enviados */
	char     in[64];
	int      fd, n, i;
	(void)pvParameters;

	/* Abrir el XBee una sola vez, lectura/escritura y NO bloqueante. */
	fd = open(XBEE_NAME, O_RDWR | O_NONBLOCK);
	s_stats.uart_ok = (fd >= 0);
	rx.len = 0;

	for (;;) {
		if (fd >= 0) {
			/* ---------------- transmision ---------------- */
			if (tx_sent >= tx_total) {
				/* tomar la siguiente linea de la cola y agregarle el terminador */
				if (xQueueReceive(s_tx_queue, &tx, 0) == pdTRUE) {
					uint16_t room = (uint16_t)(COMM_LINE_MAX - tx.len);
					uint16_t t = (term_len <= room) ? term_len : room;
					memcpy(tx.data + tx.len, kTerm, t);
					tx_total = (uint16_t)(tx.len + t);
					tx_sent = 0;
#if COMM_MIRROR_TO_STDOUT && !defined(DO_NOT_USE_JTAG_UART)
					fwrite(tx.data, 1, tx_total, stdout);
#endif
				}
			}
			if (tx_sent < tx_total) {
				/* escritura parcial: el driver acepta lo que cabe en su buffer */
				n = write(fd, tx.data + tx_sent, (size_t)(tx_total - tx_sent));
				if (n > 0) {
					tx_sent = (uint16_t)(tx_sent + n);
					s_stats.tx_bytes += (uint32_t)n;
				}
			}

			/* ---------------- recepcion ---------------- */
			n = read(fd, in, sizeof(in));
			for (i = 0; i < n; ++i) {
				char c = in[i];
				if (c == '\r' || c == '\n') {
					if (rx.len > 0u) {          /* fin de linea con contenido */
						if (xQueueSend(s_rx_queue, &rx, 0) == pdTRUE) s_stats.rx_lines++;
						else s_stats.rx_dropped++;
						rx.len = 0;
					}
				} else if (c != '\0') {         /* el '\0' del protocolo heredado se ignora */
					if (rx.len < (uint16_t)(COMM_RX_LINE_MAX - 1u)) {
						rx.data[rx.len++] = c;
					} else {
						rx.len = 0;             /* linea demasiado larga: descartar */
						s_stats.rx_dropped++;
					}
				}
			}
		}
		/* Si quedan bytes por enviar se vuelve pronto; si no, se espera el periodo. */
		vTaskDelayUntil(&last_wake, TASK_MS_2_TICKS(COMM_PERIOD_MS));
	}
}
