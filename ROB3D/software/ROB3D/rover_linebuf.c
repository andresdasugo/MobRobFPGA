/*
 * =====================================================================================
 *  ARCHIVO      : rover_linebuf.c
 *  DESCRIPCION  : Implementacion del constructor de lineas (ver rover_linebuf.h).
 *                 Modulo PORTABLE, sin printf ni memoria dinamica.
 * =====================================================================================
 */
#include <math.h>
#include "rover_linebuf.h"

/* Inicializa el constructor sobre un buffer externo y deja la cadena vacia. */
void LB_Init(linebuf_t *lb, char *storage, uint16_t cap)
{
	lb->buf      = storage;
	lb->cap      = cap;
	lb->len      = 0;
	lb->overflow = false;
	if (cap > 0) {
		lb->buf[0] = '\0';
	}
}

/* Agrega un caracter. Siempre deja espacio para el '\0' final. */
void LB_Char(linebuf_t *lb, char c)
{
	if ((uint16_t)(lb->len + 1u) < lb->cap) {
		lb->buf[lb->len++] = c;
		lb->buf[lb->len]   = '\0';
	} else {
		lb->overflow = true;
	}
}

/* Agrega una cadena terminada en '\0'. */
void LB_Str(linebuf_t *lb, const char *s)
{
	while ((s != 0) && (*s != '\0')) {
		LB_Char(lb, *s++);
	}
}

void LB_Sep(linebuf_t *lb)
{
	LB_Char(lb, ',');
}

/* Escribe un entero sin signo. Se generan los digitos al reves en un buffer temporal
 * (el digito de las unidades sale primero) y luego se copian en el orden correcto. */
void LB_UInt(linebuf_t *lb, uint32_t v)
{
	char tmp[11];               /* 4294967295 tiene 10 digitos */
	int  n = 0;
	do {
		tmp[n++] = (char)('0' + (v % 10u));
		v /= 10u;
	} while ((v != 0u) && (n < (int)sizeof(tmp)));
	while (n > 0) {
		LB_Char(lb, tmp[--n]);
	}
}

void LB_Int(linebuf_t *lb, int32_t v)
{
	if (v < 0) {
		LB_Char(lb, '-');
		/* conversion segura incluso para INT32_MIN */
		LB_UInt(lb, (uint32_t)(-(v + 1)) + 1u);
	} else {
		LB_UInt(lb, (uint32_t)v);
	}
}

/* Tabla de potencias de 10 para los decimales (hasta 9). */
static const uint32_t kPow10[10] = {
	1u, 10u, 100u, 1000u, 10000u, 100000u, 1000000u, 10000000u, 100000000u, 1000000000u
};

/* Escribe la parte fraccionaria 'frac' con exactamente 'dec' digitos (con ceros a la izq.). */
static void put_fraction(linebuf_t *lb, uint32_t frac, uint8_t dec)
{
	char tmp[10];
	int  i;
	for (i = (int)dec - 1; i >= 0; --i) {
		tmp[i] = (char)('0' + (frac % 10u));
		frac /= 10u;
	}
	for (i = 0; i < (int)dec; ++i) {
		LB_Char(lb, tmp[i]);
	}
}

/* Real de simple precision con 'dec' decimales (0..6), redondeado.
 * Valores no finitos se escriben como "nan" para que el analisis en PC los detecte. */
void LB_Float(linebuf_t *lb, float v, uint8_t dec)
{
	uint32_t scale, ip, fp;
	float    a;
	if (dec > 6u) dec = 6u;
	if (!isfinite(v)) {
		LB_Str(lb, "nan");
		return;
	}
	scale = kPow10[dec];
	a = fabsf(v);
	if (a * (float)scale > 4.0e9f) {     /* no cabe en 32 bits: usar la version double */
		LB_Double(lb, (double)v, dec);
		return;
	}
	/* redondeo al entero mas cercano en la escala elegida */
	{
		uint32_t scaled = (uint32_t)(a * (float)scale + 0.5f);
		ip = scaled / scale;
		fp = scaled % scale;
		if ((v < 0.0f) && (scaled != 0u)) {
			LB_Char(lb, '-');
		}
	}
	LB_UInt(lb, ip);
	if (dec > 0u) {
		LB_Char(lb, '.');
		put_fraction(lb, fp, dec);
	}
}

/* Real de doble precision (para latitud/longitud del GPS, que necesitan 7 decimales). */
void LB_Double(linebuf_t *lb, double v, uint8_t dec)
{
	uint64_t scaled, ip, fp, scale = 1u;
	uint8_t  i;
	if (dec > 9u) dec = 9u;
	if (!isfinite(v)) {
		LB_Str(lb, "nan");
		return;
	}
	for (i = 0; i < dec; ++i) scale *= 10u;
	if (fabs(v) * (double)scale > 1.8e19) {
		LB_Str(lb, "ovf");
		return;
	}
	scaled = (uint64_t)(fabs(v) * (double)scale + 0.5);
	ip = scaled / scale;
	fp = scaled % scale;
	if ((v < 0.0) && (scaled != 0u)) {
		LB_Char(lb, '-');
	}
	/* parte entera (puede superar 32 bits en teoria) */
	{
		char tmp[21];
		int  n = 0;
		do {
			tmp[n++] = (char)('0' + (int)(ip % 10u));
			ip /= 10u;
		} while ((ip != 0u) && (n < (int)sizeof(tmp)));
		while (n > 0) LB_Char(lb, tmp[--n]);
	}
	if (dec > 0u) {
		char tmp[10];
		int  k;
		LB_Char(lb, '.');
		for (k = (int)dec - 1; k >= 0; --k) {
			tmp[k] = (char)('0' + (int)(fp % 10u));
			fp /= 10u;
		}
		for (k = 0; k < (int)dec; ++k) LB_Char(lb, tmp[k]);
	}
}

const char *LB_CStr(const linebuf_t *lb)
{
	return lb->buf;
}
