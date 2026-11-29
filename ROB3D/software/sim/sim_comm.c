/*
 * ARCHIVO     : sim_comm.c
 * DESCRIPCION : rover_comm.h para el simulador. Las lineas "enviadas" se escriben en el
 *               archivo de registro (mismo formato que recibe el PC por el XBee) y los
 *               comandos se inyectan desde el guion de la simulacion (sim_main.c).
 */
#include <stdio.h>
#include <string.h>
#include "rover_comm.h"
#include "rover_config.h"

FILE *g_sim_log = NULL;
static char     s_rx[16][COMM_RX_LINE_MAX];
static unsigned s_rx_head, s_rx_tail;
static comm_stats_t s_stats;

void Comm_Init(void) { s_rx_head = s_rx_tail = 0; memset(&s_stats, 0, sizeof(s_stats)); s_stats.uart_ok = true; }

bool Comm_SendLine(const char *line, uint16_t len)
{
	if (len == 0) len = (uint16_t)strlen(line);
	if (g_sim_log) { fwrite(line, 1, len, g_sim_log); fputc('\n', g_sim_log); }
	s_stats.tx_lines++;
	s_stats.tx_bytes += len + 2u;
	return true;
}

/* Inyecta un comando como si hubiera llegado por radio */
void SimComm_Inject(const char *cmd)
{
	strncpy(s_rx[s_rx_head % 16], cmd, COMM_RX_LINE_MAX - 1);
	s_rx[s_rx_head % 16][COMM_RX_LINE_MAX - 1] = '\0';
	s_rx_head++;
}

uint16_t Comm_ReceiveLine(char *buf, uint16_t size)
{
	uint16_t n;
	if (s_rx_tail == s_rx_head) return 0;
	strncpy(buf, s_rx[s_rx_tail % 16], size - 1);
	buf[size - 1] = '\0';
	s_rx_tail++;
	n = (uint16_t)strlen(buf);
	s_stats.rx_lines++;
	return n;
}

uint16_t Comm_TxFree(void) { return COMM_TX_QUEUE_LEN; }
void Comm_GetStats(comm_stats_t *st) { *st = s_stats; }
