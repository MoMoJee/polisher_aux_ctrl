#include "fault_log.h"
#include "main.h"
#include <string.h>

static FaultRecord g_fault_log[FAULT_LOG_SIZE];
static uint8_t g_write_idx;
static uint32_t g_count;

void fault_log_init(void)
{
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        __HAL_RCC_CLEAR_RESET_FLAGS();
        fault_log_record(FAULT_WATCHDOG_RESET, STATE_INIT, NULL);
    }
    memset(g_fault_log, 0, sizeof(g_fault_log));
    g_write_idx = 0;
    g_count = 0;
}

void fault_log_record(FaultCode code, SystemState state, const float forces[NUM_CHANNELS])
{
    g_fault_log[g_write_idx].timestamp_s = HAL_GetTick() / 1000;
    g_fault_log[g_write_idx].code = code;
    g_fault_log[g_write_idx].state = state;
    if (forces) {
        for (int i = 0; i < NUM_CHANNELS; i++) {
            g_fault_log[g_write_idx].force_snapshot[i] = forces[i];
        }
    }
    g_write_idx = (g_write_idx + 1) % FAULT_LOG_SIZE;
    g_count++;
}

void fault_log_clear(void)
{
    memset(g_fault_log, 0, sizeof(g_fault_log));
    g_write_idx = 0;
    g_count = 0;
}

uint32_t fault_log_get_count(void) { return g_count; }

const FaultRecord *fault_log_get_entry(uint32_t index)
{
    if (index >= g_count) return NULL;
    uint8_t idx = (g_write_idx + FAULT_LOG_SIZE - 1 - index) % FAULT_LOG_SIZE;
    return &g_fault_log[idx];
}

bool fault_log_was_watchdog_reset(void)
{
    if (g_count == 0) return false;
    const FaultRecord *last = fault_log_get_entry(0);
    return last && last->code == FAULT_WATCHDOG_RESET;
}
