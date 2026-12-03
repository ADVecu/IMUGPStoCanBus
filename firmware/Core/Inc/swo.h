/**
 * @file    swo.h
 * @brief   Salida de texto por SWO (PB3, en el Tag-Connect J2) usando el ITM.
 *
 * Si no hay depurador con SWO activo, no se envia nada y no se bloquea.
 * Ver README: "Ver los datos por SWO".
 */
#ifndef SWO_H
#define SWO_H

void swo_puts(const char *s);
void swo_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif /* SWO_H */
