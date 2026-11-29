/*
 * ARCHIVO     : sim_port.c
 * DESCRIPCION : rover_port.h para el simulador: tiempo simulado, sin concurrencia real.
 */
#include "rover_port.h"
#include "sim_model.h"

uint32_t Port_TimeMs(void)      { return (uint32_t)(g_sim.t * 1000.0 + 0.5); }
void     Port_EnterCritical(void) { }
void     Port_ExitCritical(void)  { }
