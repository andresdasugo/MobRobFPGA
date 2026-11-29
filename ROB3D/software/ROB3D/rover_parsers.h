/*
 * =====================================================================================
 *  ARCHIVO      : rover_parsers.h
 *  DESCRIPCION  : Analizadores ("parsers") byte a byte de los protocolos serie de los
 *                 sensores. Se alimentan con un byte cada vez y avisan cuando completaron
 *                 una trama valida. No dependen del hardware (Modulo PORTABLE), por lo que
 *                 se pueden probar en el PC.
 *
 *  1) ULTRASONIDO MaxBotix (salida serie RS-232 invertida, 9600 8N1):
 *        'R' d d d [d] '\r'      ej. "R1234\r" = 1234 mm (HRLV) o "R078\r" = 78 pulgadas (LV)
 *     Se aceptan de 3 a 5 digitos; la conversion a mm usa ULTRASONIC_RAW_TO_MM.
 *     (El codigo original guardaba el buffer en variables locales NO estaticas dentro de la
 *      interrupcion, por lo que se perdian entre bytes: nunca podia funcionar.)
 *
 *  2) GPS NMEA 0183 (9600 8N1). Se decodifican:
 *        $--GGA : hora, latitud, longitud, calidad del fix, satelites, HDOP, altitud
 *        $--RMC : velocidad sobre el suelo y rumbo
 *     Se verifica la suma de comprobacion (checksum XOR despues de '*').
 * =====================================================================================
 */
#ifndef ROVER_PARSERS_H_
#define ROVER_PARSERS_H_

#include <stdint.h>
#include <stdbool.h>
#include "rover_types.h"

/* ------------------------- CONVERSION DE TEXTO A NUMERO ---------------------------- */
/* Versiones propias de atof/atoi. Las de newlib (strtod) reservan memoria con malloc, que
 * NO esta protegido entre tareas de FreeRTOS en este BSP; estas no usan memoria dinamica.
 * Aceptan signo, parte entera, decimales y exponente opcional (1.5e-3).
 * Devuelven true si se leyo al menos un digito. *end apunta al primer caracter no usado. */
bool Parse_Double(const char *s, double *out, const char **end);
bool Parse_Float (const char *s, float *out);
bool Parse_Long  (const char *s, long *out);

/* ------------------------------- ULTRASONIDO -------------------------------------- */
typedef struct {
	uint8_t  state;      /* 0 = esperando 'R', 1 = leyendo digitos */
	uint8_t  ndigits;
	uint32_t value;
} maxbotix_parser_t;

void MaxBotix_Reset(maxbotix_parser_t *p);
/* Devuelve true cuando se completo una lectura; 'mm' recibe la distancia en milimetros. */
bool MaxBotix_Feed (maxbotix_parser_t *p, uint8_t byte, uint16_t *mm);

/* ---------------------------------- NMEA ------------------------------------------ */
#define NMEA_MAX_SENTENCE  96

typedef struct {
	char    buf[NMEA_MAX_SENTENCE];
	uint8_t len;
	bool    in_sentence;
	uint32_t checksum_errors;
} nmea_parser_t;

void Nmea_Reset(nmea_parser_t *p);
/* Devuelve true si el byte completo una sentencia GGA o RMC valida; actualiza *gps. */
bool Nmea_Feed (nmea_parser_t *p, uint8_t byte, rover_gps_t *gps);

#endif /* ROVER_PARSERS_H_ */
