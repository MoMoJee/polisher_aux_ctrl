#ifndef PANEL_UI_H
#define PANEL_UI_H

#include "app_common.h"

void panel_ui_init(void);
void panel_ui_100ms_task(void);
void panel_ui_set_state(SystemState state);
void panel_ui_set_forces(const float forces[NUM_CHANNELS], float imbalance);
void panel_ui_set_target(float target_n);
void panel_ui_set_fault(FaultCode fault, const char *desc);
void panel_ui_set_wash_phase(const char *phase, uint32_t remaining_s);
void panel_ui_show_message(const char *line1, const char *line2);

#endif
