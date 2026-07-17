#ifndef ADS1232_QUAD_H
#define ADS1232_QUAD_H

#include "app_common.h"

void ads1232_quad_init(void);
void ads1232_quad_10ms_task(void);
bool ads1232_quad_all_ready(void);
void ads1232_quad_read_all(void);
int32_t ads1232_quad_get_raw(uint8_t ch);
bool ads1232_quad_is_valid(uint8_t ch);
uint32_t ads1232_quad_get_error_count(uint8_t ch);
void ads1232_quad_reset_errors(uint8_t ch);
void ads1232_quad_set_data_available_cb(uint8_t ch, bool ready);

#endif
