#include "safety_manager.h"
#include "main.h"
#include <string.h>

typedef struct {
    bool plate_present;
    bool arm_home;
    bool arm_wash;
    bool spindle_stop;
    bool safety_ok;
    bool water_low;
    bool air_ok;
    bool guard_closed;
} SafetyInputs;

static SafetyInputs g_inputs;
static uint32_t g_debounce_timers[8];
static bool g_safety_fault_latched;
static uint32_t g_safety_fault_timestamp;

#define DEBOUNCE_COUNT (DEBOUNCE_MS_INPUT / 10)

static bool read_input(GPIO_TypeDef *port, uint16_t pin)
{
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

void safety_manager_init(void)
{
    memset(&g_inputs, 0, sizeof(g_inputs));
    memset(g_debounce_timers, 0, sizeof(g_debounce_timers));
    g_safety_fault_latched = false;
    g_safety_fault_timestamp = 0;
}

void safety_manager_10ms_task(void)
{
    bool raw[8] = {
        read_input(DI_PLATE_PRESENT_N_GPIO_Port, DI_PLATE_PRESENT_N_Pin),
        read_input(DI_ARM_HOME_N_GPIO_Port, DI_ARM_HOME_N_Pin),
        read_input(DI_ARM_WASH_N_GPIO_Port, DI_ARM_WASH_N_Pin),
        read_input(DI_SPINDLE_STOP_N_GPIO_Port, DI_SPINDLE_STOP_N_Pin),
        !read_input(SAFETY_OK_GPIO_Port, SAFETY_OK_Pin),
        read_input(DI_WATER_LOW_N_GPIO_Port, DI_WATER_LOW_N_Pin),
        read_input(DI_AIR_OK_N_GPIO_Port, DI_AIR_OK_N_Pin),
        read_input(DI_GUARD_CLOSED_N_GPIO_Port, DI_GUARD_CLOSED_N_Pin),
    };

    bool debounced[8];
    for (int i = 0; i < 8; i++) {
        bool current = (i == 4) ? raw[i] : raw[i];
        if (current) {
            if (g_debounce_timers[i] < DEBOUNCE_COUNT) g_debounce_timers[i]++;
        } else {
            if (g_debounce_timers[i] > 0) g_debounce_timers[i]--;
        }
        debounced[i] = g_debounce_timers[i] >= DEBOUNCE_COUNT;
    }

    g_inputs.plate_present  = debounced[0];
    g_inputs.arm_home       = debounced[1];
    g_inputs.arm_wash       = debounced[2];
    g_inputs.spindle_stop   = debounced[3];
    g_inputs.safety_ok      = debounced[4];
    g_inputs.water_low      = debounced[5];
    g_inputs.air_ok         = debounced[6];
    g_inputs.guard_closed   = debounced[7];

    if (!g_inputs.safety_ok) {
        g_safety_fault_latched = true;
        g_safety_fault_timestamp = HAL_GetTick();
    }
}

bool safety_manager_safety_ok(void) { return g_inputs.safety_ok && !g_safety_fault_latched; }

bool safety_manager_act_enable_allowed(void)
{
    return safety_manager_safety_ok() && g_inputs.air_ok;
}

bool safety_manager_pressure_interlocks_ok(void)
{
    return safety_manager_safety_ok() &&
           g_inputs.plate_present &&
           g_inputs.arm_home &&
           !g_inputs.arm_wash &&
           g_inputs.air_ok;
}

bool safety_manager_wash_interlocks_ok(void)
{
    return safety_manager_safety_ok() &&
           g_inputs.spindle_stop &&
           !g_inputs.plate_present &&
           g_inputs.arm_home &&
           !g_inputs.water_low &&
           g_inputs.guard_closed;
}

uint16_t safety_manager_get_interlock_bits(void)
{
    uint16_t bits = 0;
    if (g_inputs.safety_ok)     bits |= (1 << 0);
    if (g_inputs.plate_present) bits |= (1 << 1);
    if (g_inputs.arm_home)      bits |= (1 << 2);
    if (g_inputs.spindle_stop)  bits |= (1 << 3);
    if (g_inputs.air_ok)        bits |= (1 << 4);
    return bits;
}

void safety_manager_set_safety_fault(void)
{
    g_safety_fault_latched = true;
}

bool safety_manager_get_raw_inputs(uint32_t *debounced)
{
    if (debounced) {
        *debounced = 0;
        if (g_inputs.plate_present)  *debounced |= (1 << 0);
        if (g_inputs.arm_home)       *debounced |= (1 << 1);
        if (g_inputs.arm_wash)       *debounced |= (1 << 2);
        if (g_inputs.spindle_stop)   *debounced |= (1 << 3);
        if (g_inputs.safety_ok)      *debounced |= (1 << 4);
        if (g_inputs.water_low)      *debounced |= (1 << 5);
        if (g_inputs.air_ok)         *debounced |= (1 << 6);
        if (g_inputs.guard_closed)   *debounced |= (1 << 7);
    }
    return true;
}
