/**
 * @file power_manager.h
 * @brief Encendido, monitoreo de VBUS y apagado del equipo (Core 0).
 *
 * Único módulo que escribe OFF_CNTL. Requisitos: TODO_notes.txt, sección 7.
 */
#ifndef POWER_MANAGER_H
#define POWER_MANAGER_H

#include "system_events.h"

/** Crea la tarea. Llamar antes de iniciar el scheduler. */
void power_manager_start(void);

/**
 * Entrega un evento al gestor (muestra de VIN_SENS y avance de la infusión).
 * Llamar SOLO desde event_broker.c :: broker_side_effects(). No bloquea.
 */
void power_manager_on_event(const SystemEvent_t *ev);

#endif // POWER_MANAGER_H
