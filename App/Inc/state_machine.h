#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "app_common.h"

void state_machine_init(void);
void state_machine_10ms_task(void);
SystemState state_machine_get_state(void);
const char *state_machine_get_state_name(void);
FaultCode state_machine_get_fault(void);
void state_machine_button_press(void);
void state_machine_button_wash(void);
void state_machine_button_press_long(void);
void state_machine_encoder_delta(int8_t delta);
int32_t state_machine_get_target_force_x10(void);
float state_machine_get_ramp_progress(void);

#endif
