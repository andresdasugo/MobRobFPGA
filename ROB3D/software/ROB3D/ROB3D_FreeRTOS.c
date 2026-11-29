/*
 * FreeRTOS Kernel V10.3.0
 * Copyright (C) 2020 Amazon.com, Inc. or its affiliates.  All Rights Reserved.
 */

/*
 * =====================================================================================
 *  ARCHIVO      : ROB3D_FreeRTOS.c
 *  PLATAFORMA   : Terasic DE0-Nano (Cyclone IV E) + procesador Nios II/f a 100 MHz
 *  PROYECTO     : MobRobFPGA / ROB3D  con FreeRTOS 10.3
 *  VERSION      : 2.0
 *  AUTORES      : Andres David Suarez Gomez (v1.0 - v1.3, 2020-2023)
 *                 Reestructuracion v2.0 (2026): controladores, sensores y registro.
 *  HISTORIAL    : 1.0 - Migracion completa del proyecto C a FreeRTOS
 *                 1.1 - Controlador PID y de Lyapunov
 *                 1.2 - IP core para lectura de encoders
 *                 1.3 - Comunicacion con XBee
 *                 2.0 - 5 controladores de pose + 2 de rueda, todos los sensores
 *                       (ultrasonido, acelerometro, ADC, GPS), registro de datos completo,
 *                       comandos por radio, simulador de PC y pruebas unitarias.
 *
 *  DESCRIPCION  : Punto de entrada del programa. main() hace SOLO esto:
 *                   1. Carga los parametros por defecto.
 *                   2. Inicializa el hardware y los modulos (motores apagados primero).
 *                   3. Crea las cuatro tareas.
 *                   4. Arranca el planificador de FreeRTOS (no retorna).
 *                 Todo el trabajo posterior lo hacen las tareas (ver rover_task.h).
 * =====================================================================================
 */

/* Cabeceras estandar */
#include <stddef.h>
#include <stdio.h>

/* Cabeceras del sistema (BSP generado por Nios II SBT a partir de Qsys) */
#include "system.h"

/* Planificador */
#include "FreeRTOS.h"
#include "task.h"

/* Modulos del robot */
#include "rover_config.h"
#include "rover_task.h"
#include "rover_params.h"
#include "rover_hw.h"
#include "rover_comm.h"
#include "rover_sensing.h"
#include "rover_logger.h"
#include "rover_control.h"
#include "rover_supervisor.h"

void vApplicationStackOverflowHook(TaskHandle_t xTask, signed char *pcTaskName);

/* Crea una tarea e informa si falla (por falta de memoria). */
static void create_task(TaskFunction_t fn, const char *name, uint16_t stack_words, UBaseType_t prio)
{
	if (xTaskCreate(fn, name, stack_words, NULL, prio, NULL) != pdPASS) {
		printf("[ERR] no se pudo crear la tarea %s\n", name);
		Hw_LedsWrite(0xAA);          /* patron de error visible en los LEDs */
	}
}

int main(void)
{
	/* ---- 1. Parametros ---- */
	Params_LoadDefaults();

	/* ---- 2. Hardware y modulos (ANTES del planificador: las interrupciones registradas
	 *         aqui se habilitan globalmente cuando arranca FreeRTOS) ---- */
	Hw_Init();             /* motores apagados, LEDs, pulsadores, encoders a cero */
	Comm_Init();           /* colas de radio                                        */
	Sensing_Init();        /* UART de sensores, acelerometro, ADC                   */
	Log_Init();
	Control_Init();
	Supervisor_Init();     /* lee los switches y aplica la seleccion inicial        */
	Log_Boot();            /* "$BOOT,..." queda en cola y sale al arrancar T_comm    */

	/* ---- 3. Tareas ---- */
	create_task(RoverTaskControl,    "T_ctrl", TASK_STACK_CONTROL,    TASK_PRIO_HIGH);
	create_task(RoverTaskSensing,    "T_sens", TASK_STACK_SENSING,    TASK_PRIO_MID);
	create_task(RoverTaskSupervisor, "T_supv", TASK_STACK_SUPERVISOR, TASK_PRIO_LOW);
	create_task(RoverTaskComm,       "T_comm", TASK_STACK_COMM,       TASK_PRIO_LOW);

	/* ---- 4. Arrancar el planificador ---- */
	vTaskStartScheduler();

	/* Solo se llega aqui si no hubo memoria para crear la tarea ociosa. */
	Hw_MotorsStop();
	for (;;) { }
}

/* FreeRTOS llama a esta funcion si detecta que una tarea desbordo su pila
 * (configCHECK_FOR_STACK_OVERFLOW = 2). Se detienen los motores por seguridad. */
void vApplicationStackOverflowHook(TaskHandle_t xTask, signed char *pcTaskName)
{
	(void)xTask;
	Hw_MotorsStop();
	Hw_LedsWrite(0xF0);
	printf("Tarea %s: DESBORDE DE PILA\n", pcTaskName);
	for (;;) { }
}
