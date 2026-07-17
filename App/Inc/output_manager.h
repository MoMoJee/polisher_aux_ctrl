#ifndef OUTPUT_MANAGER_H
#define OUTPUT_MANAGER_H

#include "app_common.h"

#define OUT_WATER_VALVE  0
#define OUT_AIR_VALVE    1
#define OUT_ARM_FWD      2
#define OUT_ARM_REV      3
#define OUT_DUMP_FL      4
#define OUT_DUMP_FR      5
#define OUT_DUMP_RR      6
#define OUT_DUMP_RL      7

void output_manager_init(void);
void output_manager_10ms_task(void);
void output_manager_set(uint8_t bit, bool state);
void output_manager_set_byte(uint8_t value);
void output_manager_set_pump(bool on);
void output_manager_all_off(void);
void output_manager_enable_outputs(bool enable);
bool output_manager_verify_outputs(void);

#endif
