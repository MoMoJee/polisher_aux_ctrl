#include "clean_sequence.h"
#include "output_manager.h"
#include "safety_manager.h"

static CleanPhase g_phase;
static uint32_t g_phase_start_ms;
static uint32_t g_phase_duration_ms;
static bool g_active;

void clean_sequence_init(void)
{
    g_phase = CLEAN_IDLE;
    g_active = false;
    g_phase_start_ms = 0;
    g_phase_duration_ms = 0;
}

void clean_sequence_start(void)
{
    if (!safety_manager_wash_interlocks_ok()) return;
    g_active = true;
    g_phase = CLEAN_ARM_FWD;
    g_phase_start_ms = HAL_GetTick();
    g_phase_duration_ms = WASH_ARM_TIMEOUT_SEC * 1000;
    output_manager_set(OUT_ARM_FWD, true);
    output_manager_set(OUT_ARM_REV, false);
}

void clean_sequence_stop(void)
{
    g_active = false;
    output_manager_set(OUT_ARM_FWD, false);
    output_manager_set(OUT_ARM_REV, false);
    output_manager_set(OUT_WATER_VALVE, false);
    output_manager_set(OUT_AIR_VALVE, false);
    output_manager_set_pump(false);
    if (g_phase >= CLEAN_ARM_FWD) {
        output_manager_set(OUT_ARM_REV, true);
        HAL_Delay(2000);
        output_manager_set(OUT_ARM_REV, false);
    }
    g_phase = CLEAN_IDLE;
}

void clean_sequence_10ms_task(void)
{
    if (!g_active) return;

    uint32_t elapsed = HAL_GetTick() - g_phase_start_ms;

    switch (g_phase) {
    case CLEAN_ARM_FWD:
        if (elapsed > g_phase_duration_ms) {
            output_manager_set(OUT_ARM_FWD, false);
            g_phase = CLEAN_WET;
            g_phase_start_ms = HAL_GetTick();
            g_phase_duration_ms = WASH_WET_SECONDS * 1000;
            output_manager_set(OUT_WATER_VALVE, true);
            output_manager_set(OUT_AIR_VALVE, true);
            HAL_Delay(100);
            output_manager_set_pump(true);
        }
        break;

    case CLEAN_WET:
        if (elapsed > g_phase_duration_ms) {
            output_manager_set_pump(false);
            output_manager_set(OUT_WATER_VALVE, false);
            g_phase = CLEAN_AIR;
            g_phase_start_ms = HAL_GetTick();
            g_phase_duration_ms = WASH_AIR_SECONDS * 1000;
        }
        break;

    case CLEAN_AIR:
        if (elapsed > g_phase_duration_ms) {
            output_manager_set(OUT_AIR_VALVE, false);
            g_phase = CLEAN_ARM_RETURN;
            g_phase_start_ms = HAL_GetTick();
            g_phase_duration_ms = WASH_ARM_TIMEOUT_SEC * 1000;
            output_manager_set(OUT_ARM_REV, true);
        }
        break;

    case CLEAN_ARM_RETURN:
        if (elapsed > g_phase_duration_ms) {
            output_manager_set(OUT_ARM_REV, false);
            g_phase = CLEAN_DONE;
            g_active = false;
        }
        break;

    default:
        break;
    }
}

CleanPhase clean_sequence_get_phase(void) { return g_phase; }

uint32_t clean_sequence_get_remaining_ms(void)
{
    if (!g_active) return 0;
    uint32_t elapsed = HAL_GetTick() - g_phase_start_ms;
    return (elapsed >= g_phase_duration_ms) ? 0 : (g_phase_duration_ms - elapsed);
}

const char *clean_sequence_get_phase_name(void)
{
    static const char *names[] = {"IDLE","ARM->","WET","AIR","ARM<-","DONE","ERR"};
    return names[g_phase];
}
