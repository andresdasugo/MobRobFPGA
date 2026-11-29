/*
 * =====================================================================================
 *  ARCHIVO      : rover_port_freertos.c
 *  DESCRIPCION  : Implementacion de rover_port.h sobre FreeRTOS (firmware real).
 *                 El "tick" de FreeRTOS lo genera el temporizador sys_timer de Qsys
 *                 (1 ms, ver configTICK_RATE_HZ en FreeRTOSConfig.h).
 * =====================================================================================
 */
#include "FreeRTOS.h"
#include "task.h"
#include "rover_port.h"

uint32_t Port_TimeMs(void)
{
	/* Antes de arrancar el planificador el contador vale 0, lo cual es correcto. */
	return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void Port_EnterCritical(void)
{
	taskENTER_CRITICAL();
}

void Port_ExitCritical(void)
{
	taskEXIT_CRITICAL();
}
