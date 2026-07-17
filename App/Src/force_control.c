#include "force_control.h"
#include "force_measure.h"
#include "mcp4728.h"
#include <math.h>
#include <string.h>

static PressureControl g_ctrl;
static ConfigData g_ctrl_cfg;
static const float CYL_AREA = 3.14159265f * CYLINDER_DIAMETER_MM * CYLINDER_DIAMETER_MM / 4.0f;

void force_control_init(void)
{
    memset(&g_ctrl, 0, sizeof(g_ctrl));
    memset(&g_ctrl_cfg, 0, sizeof(g_ctrl_cfg));
    g_ctrl_cfg.kp[0] = 0.15f; g_ctrl_cfg.kp[1] = 0.15f;
    g_ctrl_cfg.kp[2] = 0.15f; g_ctrl_cfg.kp[3] = 0.15f;
    g_ctrl_cfg.ki[0] = 0.02f; g_ctrl_cfg.ki[1] = 0.02f;
    g_ctrl_cfg.ki[2] = 0.02f; g_ctrl_cfg.ki[3] = 0.02f;
    g_ctrl_cfg.integral_max = 0.08f;
    g_ctrl_cfg.ramp_rate_n_s = PRESS_RAMP_RATE_N_S;
    g_ctrl_cfg.valve_limit_mpa = VALVE_MAX_MPA;
    g_ctrl_cfg.cylinder_diameter_mm = CYLINDER_DIAMETER_MM;
    g_ctrl_cfg.cylinder_efficiency = CYLINDER_EFFICIENCY;
    g_ctrl_cfg.valve_rated_mpa = VALVE_RATED_MPA;
    g_ctrl_cfg.dac_gain = 2.0f;
}

void force_control_load_config(const ConfigData *cfg)
{
    memcpy(&g_ctrl_cfg, cfg, sizeof(ConfigData));
}

void force_control_set_target(float force_n)
{
    if (force_n < FORCE_MIN_N) force_n = FORCE_MIN_N;
    if (force_n > FORCE_MAX_N) force_n = FORCE_MAX_N;
    for (int i = 0; i < NUM_CHANNELS; i++) {
        g_ctrl.setpoint_n[i] = force_n;
    }
}

void force_control_start_press(void)
{
    force_control_reset_integrators();
    g_ctrl.active = true;
    g_ctrl.ramp_current_n = 0.0f;
    g_ctrl.ramp_start_ms = HAL_GetTick();
}

void force_control_stop(void)
{
    g_ctrl.active = false;
    force_control_reset_integrators();
}

void force_control_update(void)
{
    if (!g_ctrl.active) return;

    uint32_t now = HAL_GetTick();
    float elapsed_s = (now - g_ctrl.ramp_start_ms) / 1000.0f;
    float ramp_target = g_ctrl_cfg.ramp_rate_n_s * elapsed_s;
    if (ramp_target > g_ctrl.setpoint_n[0]) ramp_target = g_ctrl.setpoint_n[0];
    g_ctrl.ramp_current_n = ramp_target;

    float eff_area = CYL_AREA * g_ctrl_cfg.cylinder_efficiency;

    for (int i = 0; i < NUM_CHANNELS; i++) {
        g_ctrl.force_n[i] = force_measure_get_force_n(i);
        bool valid = force_measure_is_valid(i);
        if (!valid) {
            g_ctrl.valve_command_mpa[i] = 0.0f;
            g_ctrl.pi[i].output = 0.0f;
            continue;
        }

        g_ctrl.feedforward_mpa[i] = ramp_target / eff_area;

        float error = ramp_target - g_ctrl.force_n[i];
        float p_term = g_ctrl_cfg.kp[i] * error;

        g_ctrl.pi[i].integral += g_ctrl_cfg.ki[i] * error * PI_DT_DEFAULT;
        if (g_ctrl.pi[i].integral > g_ctrl_cfg.integral_max) {
            g_ctrl.pi[i].integral = g_ctrl_cfg.integral_max;
            g_ctrl.pi[i].saturated = true;
        } else if (g_ctrl.pi[i].integral < -g_ctrl_cfg.integral_max) {
            g_ctrl.pi[i].integral = -g_ctrl_cfg.integral_max;
            g_ctrl.pi[i].saturated = true;
        } else {
            g_ctrl.pi[i].saturated = false;
        }

        float pi_output = p_term + g_ctrl.pi[i].integral;
        float command = g_ctrl.feedforward_mpa[i] + pi_output;

        if (command < 0.0f) command = 0.0f;
        if (command > g_ctrl_cfg.valve_limit_mpa) command = g_ctrl_cfg.valve_limit_mpa;

        if (command >= g_ctrl_cfg.valve_limit_mpa && error > 0.0f) {
            g_ctrl.pi[i].saturated = true;
        }

        g_ctrl.valve_command_mpa[i] = command;
        g_ctrl.pi[i].output = command;
    }

    float max_f = 0, min_f = 1e9;
    for (int i = 0; i < NUM_CHANNELS; i++) {
        if (g_ctrl.force_n[i] > max_f) max_f = g_ctrl.force_n[i];
        if (g_ctrl.force_n[i] < min_f) min_f = g_ctrl.force_n[i];
    }
    g_ctrl.imbalance = max_f - min_f;

    uint16_t dac_values[NUM_CHANNELS];
    for (int i = 0; i < NUM_CHANNELS; i++) {
        float voltage = g_ctrl.valve_command_mpa[i] / g_ctrl_cfg.valve_rated_mpa * 5.0f;
        if (voltage < 0.0f) voltage = 0.0f;
        if (voltage > 5.0f) voltage = 5.0f;
        dac_values[i] = (uint16_t)(voltage / 5.0f * 4095.0f);
        if (dac_values[i] > 4095) dac_values[i] = 4095;
    }
    mcp4728_write_all_channels(dac_values);
}

void force_control_get_valve_commands(float commands_mpa[NUM_CHANNELS])
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        commands_mpa[i] = g_ctrl.valve_command_mpa[i];
    }
}

void force_control_get_status(float forces[NUM_CHANNELS], float *imbalance)
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        forces[i] = g_ctrl.force_n[i];
    }
    if (imbalance) *imbalance = g_ctrl.imbalance;
}

bool force_control_is_holding(void)
{
    if (!g_ctrl.active) return false;
    for (int i = 0; i < NUM_CHANNELS; i++) {
        if (fabsf(g_ctrl.setpoint_n[i] - g_ctrl.force_n[i]) > 2.0f) return false;
    }
    return true;
}

void force_control_reset_integrators(void)
{
    for (int i = 0; i < NUM_CHANNELS; i++) {
        g_ctrl.pi[i].integral = 0.0f;
        g_ctrl.pi[i].saturated = false;
    }
}
