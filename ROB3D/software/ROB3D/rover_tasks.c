/*
 * =====================================================================================
 *  ARCHIVO      : rover_tasks.c
 *  DESCRIPCION  : Cuerpos de las tareas de FreeRTOS de control y supervision.
 *
 *  Cada tarea es un bucle infinito que:
 *     1) ejecuta la funcion *_Step() de su modulo (codigo portable),
 *     2) duerme hasta el siguiente periodo con vTaskDelayUntil().
 *  vTaskDelayUntil (y no vTaskDelay) garantiza un periodo FIJO aunque el paso tarde un
 *  tiempo variable: se despierta en  t0, t0+T, t0+2T, ...  sin acumular retrasos.
 * =====================================================================================
 */
#include "FreeRTOS.h"
#include "task.h"

#include "rover_task.h"
#include "rover_control.h"
#include "rover_supervisor.h"

void RoverTaskControl(void *pvParameters)
{
	TickType_t last_wake = xTaskGetTickCount();
	(void)pvParameters;
	for (;;) {
		Control_Step();
		vTaskDelayUntil(&last_wake, TASK_MS_2_TICKS(CONTROL_PERIOD_MS));
	}
}

void RoverTaskSupervisor(void *pvParameters)
{
	TickType_t last_wake = xTaskGetTickCount();
	(void)pvParameters;
	for (;;) {
		Supervisor_Step();
		vTaskDelayUntil(&last_wake, TASK_MS_2_TICKS(SUPERVISOR_PERIOD_MS));
	}
}
