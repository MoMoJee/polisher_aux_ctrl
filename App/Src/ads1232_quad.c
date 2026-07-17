#include "ads1232_quad.h"
#include "main.h"
#include <string.h>

static int32_t g_raw[NUM_CHANNELS];
static bool g_valid[NUM_CHANNELS];
static bool g_data_ready[NUM_CHANNELS];
static volatile bool g_ready_flags[NUM_CHANNELS];
static uint32_t g_timeout_count[NUM_CHANNELS];
static uint32_t g_consecutive_timeouts[NUM_CHANNELS];
static uint32_t g_last_ready_ms[NUM_CHANNELS];
static uint32_t g_discard_counter;
static bool g_initialized;

static const uint16_t s_dout_pins[NUM_CHANNELS] = {
    ADS_DOUT_FL_Pin, ADS_DOUT_FR_Pin, ADS_DOUT_RR_Pin, ADS_DOUT_RL_Pin
};

void ads1232_quad_init(void)
{
    memset(g_raw, 0, sizeof(g_raw));
    memset(g_valid, 0, sizeof(g_valid));
    memset(g_data_ready, 0, sizeof(g_data_ready));
    for (int i = 0; i < NUM_CHANNELS; i++) g_ready_flags[i] = false;
    memset(g_timeout_count, 0, sizeof(g_timeout_count));
    memset(g_consecutive_timeouts, 0, sizeof(g_consecutive_timeouts));
    memset(g_last_ready_ms, 0, sizeof(g_last_ready_ms));
    g_discard_counter = 0;
    g_initialized = false;
    HAL_GPIO_WritePin(ADS_SCK_GPIO_Port, ADS_SCK_Pin, GPIO_PIN_RESET);
}

void ads1232_quad_10ms_task(void)
{
    uint32_t now = HAL_GetTick();
    if (!g_initialized) return;
    for (int i = 0; i < NUM_CHANNELS; i++) {
        if (g_last_ready_ms[i] && (now - g_last_ready_ms[i] > ADC_TIMEOUT_MS)) {
            g_consecutive_timeouts[i]++;
            g_timeout_count[i]++;
            g_valid[i] = false;
            g_last_ready_ms[i] = 0;
        }
    }
}

bool ads1232_quad_all_ready(void)
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        if (!g_ready_flags[i]) return false;
    }
    return true;
}

static void produce_clocks(uint32_t count)
{
    for (uint32_t i = 0; i < count; i++) {
        HAL_GPIO_WritePin(ADS_SCK_GPIO_Port, ADS_SCK_Pin, GPIO_PIN_SET);
        for (volatile int d = 0; d < 2; d++);
        HAL_GPIO_WritePin(ADS_SCK_GPIO_Port, ADS_SCK_Pin, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 2; d++);
    }
}

void ads1232_quad_read_all(void)
{
    if (g_discard_counter < ADC_DISCARD_SAMPLES) {
        g_initialized = true;
        for (int i = 0; i < NUM_CHANNELS; i++) g_ready_flags[i] = false;
        produce_clocks(25);
        g_discard_counter++;
        return;
    }

    int32_t values[NUM_CHANNELS] = {0};
    for (int bit = 23; bit >= 0; bit--) {
        HAL_GPIO_WritePin(ADS_SCK_GPIO_Port, ADS_SCK_Pin, GPIO_PIN_SET);
        for (volatile int d = 0; d < 2; d++);
        for (int ch = 0; ch < NUM_CHANNELS; ch++) {
            if (HAL_GPIO_ReadPin(GPIOB, s_dout_pins[ch]) == GPIO_PIN_SET) {
                values[ch] |= (1 << bit);
            }
        }
        HAL_GPIO_WritePin(ADS_SCK_GPIO_Port, ADS_SCK_Pin, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 2; d++);
    }
    produce_clocks(1);

    uint32_t now = HAL_GetTick();
    for (int i = 0; i < NUM_CHANNELS; i++) {
        if (values[i] & (1 << 23)) {
            values[i] |= 0xFF000000;
        }
        g_raw[i] = values[i];
        g_valid[i] = true;
        g_ready_flags[i] = false;
        g_last_ready_ms[i] = now;
        g_consecutive_timeouts[i] = 0;
    }
}

int32_t ads1232_quad_get_raw(uint8_t ch) { return (ch < NUM_CHANNELS) ? g_raw[ch] : 0; }
bool ads1232_quad_is_valid(uint8_t ch) { return (ch < NUM_CHANNELS) ? g_valid[ch] : false; }
uint32_t ads1232_quad_get_error_count(uint8_t ch) { return (ch < NUM_CHANNELS) ? g_timeout_count[ch] : 0; }
void ads1232_quad_reset_errors(uint8_t ch) { if (ch < NUM_CHANNELS) { g_timeout_count[ch] = 0; g_consecutive_timeouts[ch] = 0; } }

void ads1232_quad_set_data_available_cb(uint8_t ch, bool ready) { if (ch < NUM_CHANNELS) g_ready_flags[ch] = ready; }
