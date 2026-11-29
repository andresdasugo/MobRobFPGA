/*
 * =====================================================================================
 *  ARCHIVO      : rover_sensing.h
 *  DESCRIPCION  : Modulo de sensado: 8 ultrasonidos (UART), acelerometro ADXL345 (SPI),
 *                 ADC de 8 canales y GPS (UART NMEA).
 *
 *  Los encoders NO estan aqui: se leen directamente en el lazo de control (rover_hw.c)
 *  porque deben leerse exactamente una vez por periodo de control.
 *
 *  FUNCIONAMIENTO:
 *    - Sensing_Init() (en main, antes del planificador) abre los dispositivos y registra
 *      las interrupciones de recepcion de las 9 UART de sensores. Cada interrupcion solo
 *      copia el byte recibido a un buffer circular (rapidisimo).
 *    - RoverTaskSensing (cada SENSING_PERIOD_MS) vacia esos buffers a traves de los parsers,
 *      lee el acelerometro y el ADC, y actualiza la "foto" de sensores.
 *    - Cualquier modulo obtiene una copia coherente con Sensing_GetSnapshot().
 *  Implementaciones: rover_sensing.c (firmware) y sim/sim_sensing.c (simulador).
 * =====================================================================================
 */
#ifndef ROVER_SENSING_H_
#define ROVER_SENSING_H_

#include "rover_types.h"

typedef struct {
	uint32_t us_bytes[ULTRASONIC_COUNT];    /* bytes recibidos por sensor           */
	uint32_t us_errors[ULTRASONIC_COUNT];   /* errores de UART (trama, overrun...)   */
	uint32_t gps_bytes, gps_errors;
	uint32_t accel_reads, adc_reads;
	uint8_t  accel_devid;                    /* debe valer 0xE5 si el ADXL345 responde */
} sensing_stats_t;

void Sensing_Init(void);
void Sensing_GetSnapshot(rover_sensors_t *out);
void Sensing_GetStats(sensing_stats_t *st);

/* Tarea de FreeRTOS (solo firmware). */
void RoverTaskSensing(void *pvParameters);

#endif /* ROVER_SENSING_H_ */
