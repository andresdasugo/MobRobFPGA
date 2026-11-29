/*
 * =====================================================================================
 *  ARCHIVO      : rover_port.h
 *  DESCRIPCION  : Servicios minimos del sistema operativo que necesita el codigo portable:
 *                 reloj en milisegundos y secciones criticas.
 *     - Firmware : rover_port_freertos.c  (usa xTaskGetTickCount y taskENTER_CRITICAL)
 *     - Simulador: sim/sim_port.c         (tiempo simulado)
 * =====================================================================================
 */
#ifndef ROVER_PORT_H_
#define ROVER_PORT_H_

#include <stdint.h>

/* Milisegundos desde el arranque. */
uint32_t Port_TimeMs(void);

/* Seccion critica: mientras esta abierta no puede ejecutarse otra tarea ni interrupcion.
 * Usar SOLO para copiar estructuras pequenas compartidas entre tareas (pocos microsegundos). */
void     Port_EnterCritical(void);
void     Port_ExitCritical(void);

#endif /* ROVER_PORT_H_ */
