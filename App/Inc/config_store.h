#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include "app_common.h"

void config_store_init(void);
bool config_store_is_valid(void);
bool config_store_load(ConfigData *config);
bool config_store_save(const ConfigData *config);
void config_store_load_defaults(ConfigData *config);
uint32_t config_store_calculate_crc(const ConfigData *config);
bool config_store_is_writing(void);

#endif
