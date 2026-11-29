/*
 * =====================================================================================
 *  ARCHIVO      : rover_comm_msgs.h
 *  DESCRIPCION  : Mensajes JSON del protocolo ORIGINAL (firmware 1.x), conservados por
 *                 compatibilidad con herramientas de PC anteriores. Se activan con
 *                 SET tel_fmt 1 (por defecto se usa el formato CSV $TEL, mas compacto).
 *
 *  Formato general:
 *     {"from":1,"to":0,"cnt":123,"type":T,"body":{...}}
 *  Tipos (comm_msg_type_t):
 *     0 MOTOR_TELEM    : {"v":[vL,vR],"c":[pwmL,pwmR],"e":[l1,l2,r1,r2]}
 *                        (v en mm/s; "c" era "corriente" en la v1.x y nunca se lleno: ahora PWM)
 *     3 CONTROL_OUTPUT : {"x":mm,"y":mm,"t":rad,"lv":mm/s,"av":rad/s,"xe":mm,"ye":mm,"te":rad}
 *  CORRECCION: en la v1.x CONTROL_OUTPUT se enviaba con "type":0 por error; ahora es 3.
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_COMM_MSGS_H_
#define ROVER_COMM_MSGS_H_

#include <stdint.h>

typedef enum {
	CommMsgType_MOTOR_TELEM    = 0,
	CommMsgType_SENSOR_TELEM   = 1,
	CommMsgType_LIDAR          = 2,
	CommMsgType_CONTROL_OUTPUT = 3,
} comm_msg_type_t;

/* Compatibilidad con la API original: envia una cadena cualquiera (to se ignora:
 * el XBee transmite a la direccion configurada en el propio modulo). */
int8_t RoverSendMsg(uint8_t to, const char *str, uint16_t len);

int8_t RoverSendMsg_MOTOR_TELEM(uint8_t from, uint8_t to, int32_t v1, int32_t v2,
                                int32_t c1, int32_t c2, int32_t el1, int32_t el2,
                                int32_t er1, int32_t er2);

int8_t RoverSendMsg_CONTROL_OUTPUT(uint8_t from, uint8_t to, int32_t x, int32_t y, float t,
                                   int32_t lv, float av, int32_t xe, int32_t ye, float te);

#endif /* ROVER_COMM_MSGS_H_ */
