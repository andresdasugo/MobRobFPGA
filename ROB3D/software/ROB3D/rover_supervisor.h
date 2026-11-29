/*
 * =====================================================================================
 *  ARCHIVO      : rover_supervisor.h
 *  DESCRIPCION  : Supervisor = "interfaz de usuario" del robot. Se ejecuta cada
 *                 SUPERVISOR_PERIOD_MS (20 ms) desde la tarea T_supv (prioridad baja).
 *
 *  RESPONSABILIDADES:
 *   - Pulsadores:  KEY0 = iniciar / detener experimento.
 *                  KEY1 = parada de emergencia + reiniciar odometria.
 *   - Switches (solo con el robot detenido, se aplican al cambiar):
 *        SW[2:0] = 0..4 -> controlador PID, LYAPUNOV, POLAR, SMC, FUZZY
 *                  5    -> modo IDENT (identificacion de motores)
 *                  6    -> modo WHEEL (prueba del lazo de velocidad)
 *                  7    -> modo MANUAL (teleoperacion por radio)
 *        SW[3]   = 0 -> mision GOAL (un objetivo),  1 -> mision SQUARE (cuadrado)
 *   - LEDs:  LED0 latido 1 Hz | LED1 experimento en curso | LED2 objetivo alcanzado
 *            LED3 seguridad/bateria baja | LED4 actividad de radio
 *            LED7..LED5 = codigo binario de la seleccion (0..7, igual que SW[2:0])
 *   - Comandos por radio (rover_commands.c), telemetria de sensores ($SEN), estado ($STA)
 *     y descarga del registro en RAM (DUMP).
 *  Modulo PORTABLE.
 * =====================================================================================
 */
#ifndef ROVER_SUPERVISOR_H_
#define ROVER_SUPERVISOR_H_

#include <stdint.h>
#include <stdbool.h>

void Supervisor_Init(void);
void Supervisor_Step(void);

/* Usadas por los comandos */
void Supervisor_LedOverride(uint8_t mask, uint32_t ms);
bool Supervisor_StartDump(void);
void Supervisor_SendStatus(void);
void Supervisor_SendSensorsNow(void);

/* Interprete de comandos (rover_commands.c). */
void Commands_Execute(const char *line);

#endif /* ROVER_SUPERVISOR_H_ */
