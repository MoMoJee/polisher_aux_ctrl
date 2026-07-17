#ifndef CLEAN_SEQUENCE_H
#define CLEAN_SEQUENCE_H

#include "app_common.h"

typedef enum {
    CLEAN_IDLE,
    CLEAN_ARM_FWD,
    CLEAN_WET,
    CLEAN_AIR,
    CLEAN_ARM_RETURN,
    CLEAN_DONE,
    CLEAN_ERROR
} CleanPhase;

void clean_sequence_init(void);
void clean_sequence_10ms_task(void);
void clean_sequence_start(void);
void clean_sequence_stop(void);
CleanPhase clean_sequence_get_phase(void);
uint32_t clean_sequence_get_remaining_ms(void);
const char *clean_sequence_get_phase_name(void);

#endif
