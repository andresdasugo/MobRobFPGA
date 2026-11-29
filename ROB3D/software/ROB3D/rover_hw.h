/*
 * =====================================================================================
 *  ARCHIVO      : rover_hw.h
 *  DESCRIPCION  : Capa de abstraccion de hardware (HAL del robot) para los ACTUADORES y
 *                 entradas simples: motores, encoders, LEDs, switches y pulsadores.
 *
 *  Esta cabecera solo declara funciones. Hay DOS implementaciones:
 *     - rover_hw.c        : la real, que escribe en los registros del Nios II (FPGA).
 *     - sim/sim_hw.c      : la del simulador de PC (modelo fisico del robot).
 *  Gracias a esto, todo el codigo de control (rover_control.c, controladores, registro...)
 *  es identico en el robot y en el simulador.
 * =====================================================================================
 */
#ifndef ROVER_HW_H_
#define ROVER_HW_H_

#include <stdint.h>
#include <stdbool.h>
#include "rover_types.h"

/* Bits de los pulsadores (eventos de "presionado") */
#define HW_KEY0   0x01u    /* KEY0: iniciar / detener experimento           */
#define HW_KEY1   0x02u    /* KEY1: parada de emergencia + reiniciar odometria */

/* Inicializa motores (apagados), LEDs, pulsadores (interrupcion) y vacia los encoders.
 * Llamar en main() ANTES de iniciar el planificador de FreeRTOS. */
void    Hw_Init(void);

/* Motores. pwm_left / pwm_right en [-255, 255]: el signo es el sentido de giro. */
void    Hw_MotorsSet(int16_t pwm_left, int16_t pwm_right);
void    Hw_MotorsStop(void);

/* Lee (y pone a cero, modo "reset on read") los cuatro contadores de encoder. */
void    Hw_EncodersRead(rover_encoders_raw_t *raw);

/* LEDs de la DE0-Nano (8 bits). */
void    Hw_LedsWrite(uint8_t value);

/* Switches SW[3:0] de la DE0-Nano. */
uint8_t Hw_SwitchesRead(void);

/* Devuelve los pulsadores presionados desde la ultima llamada (bits HW_KEYx) y los borra. */
uint8_t Hw_KeyEventsGet(void);

#endif /* ROVER_HW_H_ */
