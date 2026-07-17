#ifndef FORCE_MEASURE_H
#define FORCE_MEASURE_H

#include "app_common.h"

void force_measure_init(void);
void force_measure_update(void);
float force_measure_get_force_n(uint8_t ch);
bool force_measure_is_valid(uint8_t ch);
void force_measure_set_raw(uint8_t ch, int32_t raw);
void force_measure_set_zero_from_current(void);
bool force_measure_is_calibrated(void);
bool force_measure_check_range(uint8_t ch);
void force_measure_load_config(const ConfigData *cfg);
void force_measure_save_config(ConfigData *cfg);

#endif
