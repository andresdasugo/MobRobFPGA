/*
 * =====================================================================================
 *  ARCHIVO      : rover_mission.h
 *  DESCRIPCION  : Misiones = listas ordenadas de puntos de paso (waypoints).
 *
 *    MODE_GOAL   -> mision de 1 punto: (goal_x, goal_y, goal_th), final.
 *    MODE_SQUARE -> cuadrado de lado L recorrido en sentido antihorario:
 *                     (L,0,90)  (L,L,180)  (0,L,-90)  (0,0,0 FINAL)
 *    MODE_PATH   -> lista cargada por radio:  WPCLR  y luego  WPADD x y theta_grados ...
 *                   El ultimo punto siempre es final.
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_MISSION_H_
#define ROVER_MISSION_H_

#include "rover_types.h"
#include "rover_pose_controller.h"

typedef struct {
	rover_goal_t wp[MISSION_MAX_WAYPOINTS];
	uint8_t      count;   /* puntos cargados        */
	uint8_t      index;   /* punto activo (0..)     */
} rover_mission_t;

void  Mission_Clear      (rover_mission_t *m);
bool  Mission_Add        (rover_mission_t *m, float x, float y, float theta_rad);
void  Mission_BuildGoal  (rover_mission_t *m, float x, float y, float theta_rad);
void  Mission_BuildSquare(rover_mission_t *m, float side);
/* Marca el ultimo punto como final y asigna los radios desde g_params. */
void  Mission_Finalize   (rover_mission_t *m);
const rover_goal_t *Mission_Current(const rover_mission_t *m);
/* Pasa al siguiente punto. Devuelve false si ya no quedan (mision completa). */
bool  Mission_Advance    (rover_mission_t *m);

#endif /* ROVER_MISSION_H_ */
