/*
 * =====================================================================================
 *  ARCHIVO      : rover_mission.c
 *  DESCRIPCION  : Implementacion de las misiones de puntos de paso. Modulo PORTABLE.
 * =====================================================================================
 */
#include "rover_mission.h"
#include "rover_params.h"
#include "rover_math.h"

void Mission_Clear(rover_mission_t *m)
{
	m->count = 0;
	m->index = 0;
}

bool Mission_Add(rover_mission_t *m, float x, float y, float theta_rad)
{
	if (m->count >= MISSION_MAX_WAYPOINTS) return false;
	m->wp[m->count].x      = x;
	m->wp[m->count].y      = y;
	m->wp[m->count].theta  = wrap_angle(theta_rad);
	m->wp[m->count].final  = false;
	m->wp[m->count].radius = g_params.wp_r;
	m->count++;
	return true;
}

void Mission_Finalize(rover_mission_t *m)
{
	uint8_t i;
	for (i = 0; i < m->count; ++i) {
		m->wp[i].final  = (i == (uint8_t)(m->count - 1u));
		m->wp[i].radius = m->wp[i].final ? g_params.goal_r : g_params.wp_r;
	}
	m->index = 0;
}

void Mission_BuildGoal(rover_mission_t *m, float x, float y, float theta_rad)
{
	Mission_Clear(m);
	Mission_Add(m, x, y, theta_rad);
	Mission_Finalize(m);
}

void Mission_BuildSquare(rover_mission_t *m, float side)
{
	Mission_Clear(m);
	Mission_Add(m, side, 0.0f, 0.5f * ROVER_PI);
	Mission_Add(m, side, side, ROVER_PI);
	Mission_Add(m, 0.0f, side, -0.5f * ROVER_PI);
	Mission_Add(m, 0.0f, 0.0f, 0.0f);
	Mission_Finalize(m);
}

const rover_goal_t *Mission_Current(const rover_mission_t *m)
{
	if (m->count == 0) return 0;
	return &m->wp[(m->index < m->count) ? m->index : (uint8_t)(m->count - 1u)];
}

bool Mission_Advance(rover_mission_t *m)
{
	if ((uint8_t)(m->index + 1u) < m->count) {
		m->index++;
		return true;
	}
	return false;
}
