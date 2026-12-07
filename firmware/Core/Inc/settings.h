/**
 * @file    settings.h
 * @brief   Ajustes guardados en la ultima pagina de flash (0x0800F800, 2 KB).
 *
 * Hoy solo la calibracion de montaje. Grabar el firmware con STM32CubeProgrammer
 * borra solo las paginas que ocupa el programa, asi que la calibracion
 * sobrevive a las actualizaciones (salvo un "Full chip erase").
 */
#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdbool.h>

#include "mount_cal.h"

/** Lee la calibracion. false (y identidad) si no hay o esta corrupta. */
bool settings_load_mount_cal(mount_cal_t *c);

/** Guarda la calibracion (borra la pagina, ~40 ms con la CPU detenida). */
bool settings_save_mount_cal(const mount_cal_t *c);

/** Borra la calibracion guardada. */
bool settings_clear(void);

#endif /* SETTINGS_H */
