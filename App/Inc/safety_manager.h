#ifndef SAFETY_MANAGER_H
#define SAFETY_MANAGER_H

#include "app_common.h"

void safety_manager_init(void);
void safety_manager_10ms_task(void);
bool safety_manager_act_enable_allowed(void);
bool safety_manager_safety_ok(void);
bool safety_manager_pressure_interlocks_ok(void);
bool safety_manager_wash_interlocks_ok(void);
uint16_t safety_manager_get_interlock_bits(void);
void safety_manager_set_safety_fault(void);
bool safety_manager_get_raw_inputs(uint32_t *debounced);

#endif
