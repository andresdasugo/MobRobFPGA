/*
 * =====================================================================================
 *  ARCHIVO      : rover_parsers.c
 *  DESCRIPCION  : Implementacion de los parsers MaxBotix y NMEA. Modulo PORTABLE.
 * =====================================================================================
 */
#include <string.h>
#include "rover_parsers.h"
#include "rover_config.h"

/* ============================ CONVERSIONES NUMERICAS ============================== */

bool Parse_Double(const char *s, double *out, const char **end)
{
	double v = 0.0, frac = 0.1;
	int    sign = 1, exp_sign = 1, exp_val = 0, digits = 0;

	while (*s == ' ' || *s == '\t') ++s;
	if (*s == '+' || *s == '-') { if (*s == '-') sign = -1; ++s; }
	while (*s >= '0' && *s <= '9') { v = v * 10.0 + (double)(*s - '0'); ++s; ++digits; }
	if (*s == '.') {
		++s;
		while (*s >= '0' && *s <= '9') { v += frac * (double)(*s - '0'); frac *= 0.1; ++s; ++digits; }
	}
	if (digits > 0 && (*s == 'e' || *s == 'E')) {
		const char *save = s++;
		if (*s == '+' || *s == '-') { if (*s == '-') exp_sign = -1; ++s; }
		if (*s >= '0' && *s <= '9') {
			while (*s >= '0' && *s <= '9') { exp_val = exp_val * 10 + (*s - '0'); ++s; }
			while (exp_val-- > 0) v = (exp_sign > 0) ? v * 10.0 : v * 0.1;
		} else {
			s = save;   /* la 'e' no era un exponente */
		}
	}
	if (end) *end = s;
	*out = (double)sign * v;
	return digits > 0;
}

bool Parse_Float(const char *s, float *out)
{
	double d = 0.0;
	bool ok = Parse_Double(s, &d, 0);
	*out = (float)d;
	return ok;
}

bool Parse_Long(const char *s, long *out)
{
	double d = 0.0;
	bool ok = Parse_Double(s, &d, 0);
	*out = (long)d;
	return ok;
}

/* atof/atoi/atol locales sin memoria dinamica (para el parser NMEA) */
static double my_atof(const char *s) { double d = 0.0; (void)Parse_Double(s, &d, 0); return d; }
static long   my_atol(const char *s) { long l = 0; (void)Parse_Long(s, &l); return l; }

/* ================================== MAXBOTIX ===================================== */

void MaxBotix_Reset(maxbotix_parser_t *p)
{
	p->state = 0;
	p->ndigits = 0;
	p->value = 0;
}

bool MaxBotix_Feed(maxbotix_parser_t *p, uint8_t c, uint16_t *mm)
{
	if (c == 'R') {                       /* inicio de trama: empezar de cero */
		p->state = 1;
		p->ndigits = 0;
		p->value = 0;
		return false;
	}
	if (p->state != 1) {
		return false;                     /* basura fuera de trama: ignorar */
	}
	if ((c >= '0') && (c <= '9')) {
		if (p->ndigits < 5u) {
			p->value = p->value * 10u + (uint32_t)(c - '0');
			p->ndigits++;
			return false;
		}
		MaxBotix_Reset(p);                /* demasiados digitos: trama corrupta */
		return false;
	}
	if (c == '\r') {
		bool ok = (p->ndigits >= 3u);
		if (ok) {
			float v = (float)p->value * ULTRASONIC_RAW_TO_MM;
			if (v > 65535.0f) v = 65535.0f;
			*mm = (uint16_t)(v + 0.5f);
		}
		MaxBotix_Reset(p);
		return ok;
	}
	MaxBotix_Reset(p);                    /* caracter inesperado */
	return false;
}

/* ==================================== NMEA ======================================= */

void Nmea_Reset(nmea_parser_t *p)
{
	p->len = 0;
	p->in_sentence = false;
}

static int hexval(char c)
{
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	return -1;
}

/* Divide la sentencia (sin '$' ni '*CS') en campos separados por comas.
 * Reemplaza las comas por '\0' y guarda punteros al inicio de cada campo. */
static int split_fields(char *s, char *fields[], int max_fields)
{
	int n = 0;
	fields[n++] = s;
	while (*s != '\0' && n < max_fields) {
		if (*s == ',') {
			*s = '\0';
			fields[n++] = s + 1;
		}
		++s;
	}
	return n;
}

/* Convierte "ddmm.mmmm" (lat) o "dddmm.mmmm" (lon) + hemisferio a grados decimales. */
static double nmea_to_degrees(const char *f, const char *hemi)
{
	double raw, deg, minutes;
	if (f[0] == '\0') return 0.0;
	raw = my_atof(f);
	deg = (double)((int)(raw / 100.0));
	minutes = raw - deg * 100.0;
	deg += minutes / 60.0;
	if ((hemi[0] == 'S') || (hemi[0] == 'W')) deg = -deg;
	return deg;
}

static bool parse_sentence(nmea_parser_t *p, rover_gps_t *gps)
{
	char *star, *fields[20];
	int   n, cs = 0;
	char *body;

	p->buf[p->len] = '\0';
	/* ---- verificar checksum: XOR de todos los caracteres entre '$' y '*' ---- */
	star = strchr(p->buf, '*');
	if (star == 0 || (star - p->buf) < 6) return false;
	for (body = p->buf; body < star; ++body) cs ^= (unsigned char)*body;
	if (hexval(star[1]) < 0 || hexval(star[2]) < 0) return false;
	if (cs != (hexval(star[1]) * 16 + hexval(star[2]))) {
		p->checksum_errors++;
		return false;
	}
	*star = '\0';

	n = split_fields(p->buf, fields, 20);
	/* fields[0] = "GPGGA", "GNGGA", "GPRMC"... se mira desde el tercer caracter */
	if (strlen(fields[0]) < 5) return false;

	if (strcmp(fields[0] + 2, "GGA") == 0 && n >= 10) {
		/* $GPGGA,hhmmss.ss,lat,N,lon,E,fix,sats,hdop,alt,M,... */
		gps->utc_hhmmss = (uint32_t)my_atol(fields[1]);
		gps->fix        = (uint8_t)my_atol(fields[6]);
		gps->satellites = (uint8_t)my_atol(fields[7]);
		gps->hdop       = (float)my_atof(fields[8]);
		gps->alt_m      = (float)my_atof(fields[9]);
		if (gps->fix > 0) {
			gps->lat_deg = nmea_to_degrees(fields[2], fields[3]);
			gps->lon_deg = nmea_to_degrees(fields[4], fields[5]);
		}
		gps->sentences++;
		return true;
	}
	if (strcmp(fields[0] + 2, "RMC") == 0 && n >= 9) {
		/* $GPRMC,hhmmss,A,lat,N,lon,E,speed_knots,course,... */
		if (fields[2][0] == 'A') {
			gps->speed_mps  = (float)(my_atof(fields[7]) * 0.514444);   /* nudos -> m/s */
			gps->course_deg = (float)my_atof(fields[8]);
		}
		gps->sentences++;
		return true;
	}
	return false;
}

bool Nmea_Feed(nmea_parser_t *p, uint8_t c, rover_gps_t *gps)
{
	if (c == '$') {                        /* inicio de sentencia */
		p->len = 0;
		p->in_sentence = true;
		return false;
	}
	if (!p->in_sentence) return false;
	if (c == '\r' || c == '\n') {          /* fin de sentencia */
		bool ok = parse_sentence(p, gps);
		Nmea_Reset(p);
		return ok;
	}
	if (p->len < (NMEA_MAX_SENTENCE - 1u)) {
		p->buf[p->len++] = (char)c;
	} else {
		Nmea_Reset(p);                     /* demasiado larga: descartar */
	}
	return false;
}
