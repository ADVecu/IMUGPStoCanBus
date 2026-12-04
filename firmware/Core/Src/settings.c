/**
 * @file    settings.c
 * @brief   Ajustes en flash. Ver settings.h.
 */
#include "settings.h"
#include "main.h"

#include <string.h>

#define SETTINGS_ADDR       0x0800F800U
#define SETTINGS_MAGIC      0x4C41434DU     /* "MCAL" */
#define SETTINGS_VERSION    1U

typedef struct {
    uint32_t magic;
    uint32_t version;
    float    r[3][3];
    float    roll_deg;
    float    pitch_deg;
    uint32_t check;     /* suma de verificacion de todo lo anterior */
} settings_rec_t;

static uint32_t checksum(const settings_rec_t *s)
{
    const uint32_t *w = (const uint32_t *)s;
    uint32_t n = (sizeof(*s) - sizeof(s->check)) / 4U;
    uint32_t h = 0x811C9DC5U;
    for (uint32_t i = 0; i < n; i++) {
        h = (h ^ w[i]) * 16777619U;
    }
    return h;
}

bool settings_load_mount_cal(mount_cal_t *c)
{
    settings_rec_t s;
    memcpy(&s, (const void *)SETTINGS_ADDR, sizeof(s));
    mount_cal_identity(c);
    if (s.magic != SETTINGS_MAGIC || s.version != SETTINGS_VERSION || s.check != checksum(&s)) {
        return false;
    }
    memcpy(c->r, s.r, sizeof(c->r));
    c->roll_deg = s.roll_deg;
    c->pitch_deg = s.pitch_deg;
    c->valid = true;
    return true;
}

static bool erase_page(void)
{
    FLASH_EraseInitTypeDef e = {0};
    uint32_t err = 0;
    e.TypeErase   = FLASH_TYPEERASE_PAGES;
    e.PageAddress = SETTINGS_ADDR;
    e.NbPages     = 1;
    return HAL_FLASHEx_Erase(&e, &err) == HAL_OK;
}

bool settings_save_mount_cal(const mount_cal_t *c)
{
    settings_rec_t s;
    memset(&s, 0, sizeof(s));
    s.magic = SETTINGS_MAGIC;
    s.version = SETTINGS_VERSION;
    memcpy(s.r, c->r, sizeof(s.r));
    s.roll_deg = c->roll_deg;
    s.pitch_deg = c->pitch_deg;
    s.check = checksum(&s);

    bool ok = (HAL_FLASH_Unlock() == HAL_OK) && erase_page();
    const uint32_t *w = (const uint32_t *)&s;
    for (uint32_t i = 0; ok && i < sizeof(s) / 4U; i++) {
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, SETTINGS_ADDR + 4U * i, w[i]) == HAL_OK;
    }
    HAL_FLASH_Lock();
    return ok && memcmp(&s, (const void *)SETTINGS_ADDR, sizeof(s)) == 0;
}

bool settings_clear(void)
{
    bool ok = (HAL_FLASH_Unlock() == HAL_OK) && erase_page();
    HAL_FLASH_Lock();
    return ok;
}
