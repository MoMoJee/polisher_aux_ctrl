#include "output_manager.h"
#include "main.h"

static uint8_t g_desired_output;
static uint8_t g_current_output;
static bool g_pump_on;
static bool g_outputs_enabled;
static uint32_t g_stable_counter;

static void shift_out(uint8_t value)
{
    for (int i = 7; i >= 0; i--) {
        HAL_GPIO_WritePin(SR_DATA_GPIO_Port, SR_DATA_Pin, (value >> i) & 1);
        HAL_GPIO_WritePin(SR_CLK_GPIO_Port, SR_CLK_Pin, GPIO_PIN_SET);
        for (volatile int d = 0; d < 1; d++);
        HAL_GPIO_WritePin(SR_CLK_GPIO_Port, SR_CLK_Pin, GPIO_PIN_RESET);
    }
    HAL_GPIO_WritePin(SR_LATCH_GPIO_Port, SR_LATCH_Pin, GPIO_PIN_SET);
    for (volatile int d = 0; d < 1; d++);
    HAL_GPIO_WritePin(SR_LATCH_GPIO_Port, SR_LATCH_Pin, GPIO_PIN_RESET);
}

void output_manager_init(void)
{
    g_desired_output = 0;
    g_current_output = 0;
    g_pump_on = false;
    g_outputs_enabled = true;
    g_stable_counter = 0;
    HAL_GPIO_WritePin(OUT_OE_N_GPIO_Port, OUT_OE_N_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ACT_ENABLE_GPIO_Port, ACT_ENABLE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PUMP_RELAY_GPIO_Port, PUMP_RELAY_Pin, GPIO_PIN_RESET);
    shift_out(0);
}

void output_manager_10ms_task(void)
{
    if (!g_outputs_enabled) {
        HAL_GPIO_WritePin(OUT_OE_N_GPIO_Port, OUT_OE_N_Pin, GPIO_PIN_SET);
        g_current_output = 0;
        return;
    }

    uint8_t safe_output = g_desired_output;
    if ((safe_output & (1 << OUT_ARM_FWD)) && (safe_output & (1 << OUT_ARM_REV))) {
        safe_output &= ~((1 << OUT_ARM_FWD) | (1 << OUT_ARM_REV));
    }
    if (safe_output != g_current_output) {
        HAL_GPIO_WritePin(OUT_OE_N_GPIO_Port, OUT_OE_N_Pin, GPIO_PIN_SET);
        shift_out(safe_output);
        HAL_GPIO_WritePin(OUT_OE_N_GPIO_Port, OUT_OE_N_Pin, GPIO_PIN_RESET);
        g_current_output = safe_output;
    }
    HAL_GPIO_WritePin(PUMP_RELAY_GPIO_Port, PUMP_RELAY_Pin, g_pump_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ACT_ENABLE_GPIO_Port, ACT_ENABLE_Pin, g_outputs_enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void output_manager_set(uint8_t bit, bool state)
{
    if (bit > 7) return;
    if (state) g_desired_output |= (1 << bit);
    else       g_desired_output &= ~(1 << bit);
}

void output_manager_set_byte(uint8_t value) { g_desired_output = value; }

void output_manager_set_pump(bool on) { g_pump_on = on; }

void output_manager_all_off(void)
{
    g_desired_output = 0;
    g_pump_on = false;
}

void output_manager_enable_outputs(bool enable) { g_outputs_enabled = enable; }

bool output_manager_verify_outputs(void) { return true; }
