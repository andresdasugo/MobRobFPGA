/*
 * =====================================================================================
 *  ARCHIVO      : rover_comm.h
 *  DESCRIPCION  : Modulo de comunicaciones por radio (XBee conectado a la UART "XBEE",
 *                 115200 baudios 8N1).
 *
 *  FUNCIONAMIENTO:
 *    - Cualquier tarea llama a Comm_SendLine() para enviar una linea de texto. La linea se
 *      COPIA en una cola de FreeRTOS (no se usa malloc) y la funcion retorna de inmediato.
 *    - La tarea RoverTaskComm (prioridad baja) saca las lineas de la cola, les agrega el
 *      terminador COMM_LINE_TERMINATOR y las escribe en la UART sin bloquearse.
 *    - La misma tarea lee los bytes recibidos, arma lineas (terminadas en '\r' o '\n') y las
 *      deja en una cola de recepcion que el supervisor consulta con Comm_ReceiveLine().
 *  Si la cola de transmision esta llena, la linea se descarta y se cuenta en tx_dropped
 *  (el registro en RAM + comando DUMP permite recuperar los datos del lazo de control).
 *
 *  Implementaciones: rover_comm.c (firmware, FreeRTOS + HAL) y sim/sim_comm.c (simulador).
 * =====================================================================================
 */
#ifndef ROVER_COMM_H_
#define ROVER_COMM_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	uint32_t tx_lines;      /* lineas encoladas para enviar          */
	uint32_t tx_dropped;    /* lineas descartadas por cola llena     */
	uint32_t tx_bytes;      /* bytes escritos en la UART             */
	uint32_t rx_lines;      /* lineas (comandos) recibidas           */
	uint32_t rx_dropped;    /* lineas recibidas descartadas          */
	bool     uart_ok;       /* la UART del XBee se abrio con exito   */
} comm_stats_t;

/* Crea las colas. Llamar en main() ANTES de crear las tareas. */
void     Comm_Init(void);

/* Encola una linea (sin terminador) para enviarla. len = 0 -> se usa strlen(line).
 * Devuelve true si se encolo, false si se descarto. Nunca bloquea. */
bool     Comm_SendLine(const char *line, uint16_t len);

/* Copia en 'buf' la siguiente linea recibida (terminada en '\0'). Devuelve su longitud
 * o 0 si no hay ninguna. Nunca bloquea. */
uint16_t Comm_ReceiveLine(char *buf, uint16_t size);

/* Espacios libres en la cola de transmision (para no saturarla durante un DUMP). */
uint16_t Comm_TxFree(void);

void     Comm_GetStats(comm_stats_t *st);

/* Tarea de FreeRTOS (solo firmware). */
void     RoverTaskComm(void *pvParameters);

#endif /* ROVER_COMM_H_ */
