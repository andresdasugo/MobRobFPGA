/*
 * =====================================================================================
 *  ARCHIVO      : rover_linebuf.h
 *  DESCRIPCION  : "Constructor de lineas de texto" para la telemetria.
 *
 *  POR QUE EXISTE:
 *    En el Nios II no hay unidad de punto flotante y la funcion sprintf("%f") de newlib
 *    (a) es lenta y (b) reserva memoria dinamica internamente (malloc), lo cual NO es seguro
 *    cuando varias tareas de FreeRTOS la usan a la vez. Este modulo arma lineas de texto
 *    con enteros y numeros con decimales sin usar printf ni malloc: es rapido, reentrante
 *    (cada tarea usa su propio buffer) y nunca se sale del buffer (protege desbordes).
 *
 *  USO TIPICO:
 *      char txt[COMM_LINE_MAX];
 *      linebuf_t lb;
 *      LB_Init(&lb, txt, sizeof(txt));
 *      LB_Str(&lb, "$TEL");  LB_Sep(&lb);  LB_Int(&lb, 42);  LB_Sep(&lb);  LB_Float(&lb, 3.14159f, 3);
 *      -> txt = "$TEL,42,3.142"
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_LINEBUF_H_
#define ROVER_LINEBUF_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	char     *buf;        /* memoria donde se escribe la linea (la aporta quien llama) */
	uint16_t  cap;        /* capacidad total en bytes (incluye el '\0' final)          */
	uint16_t  len;        /* caracteres escritos hasta ahora                           */
	bool      overflow;   /* true si algo no cupo (la linea queda truncada)            */
} linebuf_t;

void        LB_Init  (linebuf_t *lb, char *storage, uint16_t cap);
void        LB_Char  (linebuf_t *lb, char c);
void        LB_Str   (linebuf_t *lb, const char *s);
void        LB_Sep   (linebuf_t *lb);                          /* agrega una coma ','        */
void        LB_Int   (linebuf_t *lb, int32_t v);               /* entero con signo           */
void        LB_UInt  (linebuf_t *lb, uint32_t v);              /* entero sin signo           */
void        LB_Float (linebuf_t *lb, float v, uint8_t dec);    /* real con 'dec' decimales   */
void        LB_Double(linebuf_t *lb, double v, uint8_t dec);   /* real de doble precision    */
const char *LB_CStr  (const linebuf_t *lb);                    /* cadena terminada en '\0'   */

#endif /* ROVER_LINEBUF_H_ */
