#include "force_measure.h"
#include "ads1232_quad.h"
#include <math.h>
#include <string.h>

static float g_zero[NUM_CHANNELS];
static float g_scale[NUM_CHANNELS];
static ChannelData g_channels[NUM_CHANNELS];
static bool g_calibrated;
static uint32_t g_filter_tau_samples;

void force_measure_init(void)
{
    memset(g_channels, 0, sizeof(g_channels));
    g_calibrated = false;
    g_filter_tau_samples = (uint32_t)(FILTER_TAU_MS / 12.5f);
    if (g_filter_tau_samples < 1) g_filter_tau_samples = 1;
    for (int i = 0; i < NUM_CHANNELS; i++) {
        g_zero[i] = 0.0f;
        g_scale[i] = 1.0f;
    }
}

void force_measure_load_config(const ConfigData *cfg)
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        g_zero[i] = cfg->cal_zero[i];
        g_scale[i] = cfg->cal_scale[i];
    }
    g_calibrated = true;
}

void force_measure_save_config(ConfigData *cfg)
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        cfg->cal_zero[i] = g_zero[i];
        cfg->cal_scale[i] = g_scale[i];
    }
}

bool force_measure_is_calibrated(void) { return g_calibrated; }

void force_measure_update(void)
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        int32_t raw = ads1232_quad_get_raw(i);
        g_channels[i].raw = raw;

        float alpha = 1.0f / (float)(g_filter_tau_samples + 1);
        float filtered = (float)raw * alpha + (float)g_channels[i].filtered_raw * (1.0f - alpha);
        g_channels[i].filtered_raw = (int32_t)filtered;

        g_channels[i].force_n = ((float)(g_channels[i].filtered_raw) - g_zero[i]) * g_scale[i];

        g_channels[i].valid = ads1232_quad_is_valid(i);
        g_channels[i].error_count = ads1232_quad_get_error_count(i);
        g_channels[i].last_timestamp_ms = HAL_GetTick();
    }
}

void force_measure_set_raw(uint8_t ch, int32_t raw)
{
    if (ch >= NUM_CHANNELS) return;
    g_channels[ch].raw = raw;
    g_channels[ch].force_n = ((float)raw - g_zero[ch]) * g_scale[ch];
}

float force_measure_get_force_n(uint8_t ch)
{
    return (ch < NUM_CHANNELS) ? g_channels[ch].force_n : 0.0f;
}

bool force_measure_is_valid(uint8_t ch)
{
    return (ch < NUM_CHANNELS) ? g_channels[ch].valid : false;
}

void force_measure_set_zero_from_current(void)
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        g_zero[i] = (float)g_channels[i].filtered_raw;
    }
}

bool force_measure_check_range(uint8_t ch)
{
    if (ch >= NUM_CHANNELS) return false;
    int32_t raw = g_channels[ch].raw;
    if (raw >= 0x7FFFFF || raw <= -0x7FFFFF) return false;
    if (fabsf(g_channels[ch].force_n) > FORCE_ABS_MAX_N) return false;
    return true;
}
