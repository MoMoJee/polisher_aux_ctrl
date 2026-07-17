#ifndef FORCE_CONTROL_H
#define FORCE_CONTROL_H

#include "app_common.h"

void force_control_init(void);
void force_control_set_target(float force_n);
void force_control_start_press(void);
void force_control_stop(void);
void force_control_update(void);
void force_control_get_valve_commands(float commands_mpa[NUM_CHANNELS]);
void force_control_get_status(float forces[NUM_CHANNELS], float *imbalance);
bool force_control_is_holding(void);
void force_control_reset_integrators(void);
void force_control_load_config(const ConfigData *cfg);

#endif
