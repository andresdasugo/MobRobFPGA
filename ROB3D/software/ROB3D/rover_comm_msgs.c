/*
 * =====================================================================================
 *  ARCHIVO      : rover_comm_msgs.c
 *  DESCRIPCION  : Implementacion de los mensajes JSON heredados (ver cabecera).
 *                 Se reescribio con rover_linebuf (sin sprintf("%f") ni malloc).
 *                 Modulo PORTABLE.
 * =====================================================================================
 */
#include "rover_comm_msgs.h"
#include "rover_comm.h"
#include "rover_linebuf.h"
#include "rover_config.h"

static volatile uint32_t s_msg_cnt = 0;    /* contador de mensajes ("cnt") */

int8_t RoverSendMsg(uint8_t to, const char *str, uint16_t len)
{
	(void)to;
	return Comm_SendLine(str, len) ? 0 : -2;   /* -2 = COMM_ERR_QUEUE_FULL de la v1.x */
}

/* Cabecera comun {"from":..,"to":..,"cnt":..,"type":..,"body":{ */
static void header(linebuf_t *lb, uint8_t from, uint8_t to, comm_msg_type_t type)
{
	LB_Str(lb, "{\"from\":");  LB_UInt(lb, from);
	LB_Str(lb, ",\"to\":");    LB_UInt(lb, to);
	LB_Str(lb, ",\"cnt\":");   LB_UInt(lb, s_msg_cnt++);
	LB_Str(lb, ",\"type\":");  LB_UInt(lb, (uint32_t)type);
	LB_Str(lb, ",\"body\":{");
}

int8_t RoverSendMsg_MOTOR_TELEM(uint8_t from, uint8_t to, int32_t v1, int32_t v2,
                                int32_t c1, int32_t c2, int32_t el1, int32_t el2,
                                int32_t er1, int32_t er2)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt));
	header(&lb, from, to, CommMsgType_MOTOR_TELEM);
	LB_Str(&lb, "\"v\":[");  LB_Int(&lb, v1);  LB_Sep(&lb); LB_Int(&lb, v2);
	LB_Str(&lb, "],\"c\":["); LB_Int(&lb, c1); LB_Sep(&lb); LB_Int(&lb, c2);
	LB_Str(&lb, "],\"e\":["); LB_Int(&lb, el1); LB_Sep(&lb); LB_Int(&lb, el2);
	LB_Sep(&lb); LB_Int(&lb, er1); LB_Sep(&lb); LB_Int(&lb, er2);
	LB_Str(&lb, "]}}");
	return RoverSendMsg(to, LB_CStr(&lb), lb.len);
}

int8_t RoverSendMsg_CONTROL_OUTPUT(uint8_t from, uint8_t to, int32_t x, int32_t y, float t,
                                   int32_t lv, float av, int32_t xe, int32_t ye, float te)
{
	char txt[COMM_LINE_MAX];
	linebuf_t lb;
	LB_Init(&lb, txt, sizeof(txt));
	header(&lb, from, to, CommMsgType_CONTROL_OUTPUT);
	LB_Str(&lb, "\"x\":");    LB_Int(&lb, x);
	LB_Str(&lb, ",\"y\":");   LB_Int(&lb, y);
	LB_Str(&lb, ",\"t\":");   LB_Float(&lb, t, 6);
	LB_Str(&lb, ",\"lv\":");  LB_Int(&lb, lv);
	LB_Str(&lb, ",\"av\":");  LB_Float(&lb, av, 6);
	LB_Str(&lb, ",\"xe\":");  LB_Int(&lb, xe);
	LB_Str(&lb, ",\"ye\":");  LB_Int(&lb, ye);
	LB_Str(&lb, ",\"te\":");  LB_Float(&lb, te, 6);
	LB_Str(&lb, "}}");
	return RoverSendMsg(to, LB_CStr(&lb), lb.len);
}
