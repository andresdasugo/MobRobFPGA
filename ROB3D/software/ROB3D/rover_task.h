/*
 * =====================================================================================
 *  ARCHIVO      : rover_task.h
 *  DESCRIPCION  : Parametros de las tareas de FreeRTOS: prioridades, tamanos de pila y
 *                 conversion de milisegundos a "ticks".
 *
 *  TAREAS DEL SISTEMA (todas periodicas, ver rover_config.h para los periodos):
 *
 *    Nombre   Funcion              Prioridad   Periodo   Que hace
 *    -------  -------------------  ----------  --------  ---------------------------------
 *    T_ctrl   RoverTaskControl     ALTA (3)      50 ms   odometria, control, motores, registro
 *    T_sens   RoverTaskSensing     MEDIA (2)     10 ms   ultrasonidos, GPS, acelerometro, ADC
 *    T_supv   RoverTaskSupervisor  BAJA (1)      20 ms   comandos, botones, switches, LEDs
 *    T_comm   RoverTaskComm        BAJA (1)       2 ms   transmision/recepcion por XBee
 *    (IDLE)   tarea ociosa de FreeRTOS, prioridad 0
 *
 *  Con planificacion expropiativa (configUSE_PREEMPTION = 1) la tarea de control
 *  interrumpe a cualquier otra en cuanto le toca ejecutarse, por eso su periodo es exacto.
 *  Las tareas de igual prioridad (T_supv y T_comm) se reparten el procesador por turnos.
 * =====================================================================================
 */
#ifndef ROVER_TASK_H_
#define ROVER_TASK_H_

#include "rover_config.h"

/* Prioridades (tskIDLE_PRIORITY = 0; configMAX_PRIORITIES = 5) */
#define TASK_PRIO_LOW               (tskIDLE_PRIORITY + 1)
#define TASK_PRIO_MID               (tskIDLE_PRIORITY + 2)
#define TASK_PRIO_HIGH              (tskIDLE_PRIORITY + 3)

/* Tamano de pila en PALABRAS de 32 bits (configMINIMAL_STACK_SIZE = 1024 palabras = 4 KB).
 * Se dejan pilas holgadas (16 KB - 64 KB): sobra memoria (16 MB de heap en la SDRAM) y
 * las funciones de registro usan buffers de ~300 B en la pila. El gancho
 * vApplicationStackOverflowHook avisa si alguna se desborda. */
#define TASK_STACK_CONTROL          (16 * configMINIMAL_STACK_SIZE)
#define TASK_STACK_SENSING          (8  * configMINIMAL_STACK_SIZE)
#define TASK_STACK_SUPERVISOR       (16 * configMINIMAL_STACK_SIZE)
#define TASK_STACK_COMM             (8  * configMINIMAL_STACK_SIZE)

/* MACRO: TASK_MS_2_TICKS - convierte milisegundos en ticks del sistema operativo */
#define TASK_MS_2_TICKS(time_ms)    ((TickType_t)((time_ms) / portTICK_PERIOD_MS))

/* Tareas definidas en rover_tasks.c */
void RoverTaskControl(void *pvParameters);
void RoverTaskSupervisor(void *pvParameters);

#endif /* ROVER_TASK_H_ */
