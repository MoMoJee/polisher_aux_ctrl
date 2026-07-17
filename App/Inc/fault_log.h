#ifndef FAULT_LOG_H
#define FAULT_LOG_H

#include "app_common.h"

void fault_log_init(void);
void fault_log_record(FaultCode code, SystemState state, const float forces[NUM_CHANNELS]);
void fault_log_clear(void);
uint32_t fault_log_get_count(void);
const FaultRecord *fault_log_get_entry(uint32_t index);
bool fault_log_was_watchdog_reset(void);

#endif
