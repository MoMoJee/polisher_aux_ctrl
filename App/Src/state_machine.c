#include "state_machine.h"
#include "safety_manager.h"
#include "force_control.h"
#include "force_measure.h"
#include "output_manager.h"
#include "mcp4728.h"
#include "clean_sequence.h"
#include "fault_log.h"
#include <string.h>

static SystemState g_state;
static FaultCode g_fault_code;
static int32_t g_target_force_x10;

static const char *s_state_names[] = {
    "INIT", "READY", "RAMP", "HOLD", "RELEASE", "WASH_MOVE",
    "WASH_WET", "WASH_AIR", "WASH_RTN", "FAULT"
};

static void enter_state(SystemState new_state)
{
    if (g_state == new_state) return;
    g_state = new_state;
    switch (new_state) {
    case STATE_INIT:
    case STATE_FAULT:
        force_control_stop();
        output_manager_all_off();
        output_manager_enable_outputs(false);
        mcp4728_set_all_zero();
        break;
    case STATE_READY:
        force_control_stop();
        output_manager_all_off();
        mcp4728_set_all_zero();
        break;
    case STATE_PRESS_RAMP:
        force_control_set_target(g_target_force_x10 / 10.0f);
        force_control_start_press();
        output_manager_enable_outputs(true);
        break;
    case STATE_PRESS_HOLD:
        output_manager_enable_outputs(true);
        break;
    case STATE_RELEASE:
        force_control_stop();
        mcp4728_set_all_zero();
        for (int i = 0; i < NUM_CHANNELS; i++) output_manager_set(OUT_DUMP_FL + i, true);
        output_manager_enable_outputs(true);
        break;
    default:
        break;
    }
}

static void set_fault(FaultCode code)
{
    g_fault_code = code;
    float forces[NUM_CHANNELS];
    force_control_get_status(forces, NULL);
    fault_log_record(code, g_state, forces);
    enter_state(STATE_FAULT);
}

void state_machine_init(void)
{
    g_state = STATE_INIT;
    g_fault_code = FAULT_NONE;
    g_target_force_x10 = 500;
}

void state_machine_10ms_task(void)
{
    if (!safety_manager_safety_ok() && g_state != STATE_FAULT && g_state != STATE_INIT) {
        set_fault(FAULT_SAFETY_OPEN);
        return;
    }

    switch (g_state) {
    case STATE_INIT:
        if (force_measure_is_calibrated() && safety_manager_safety_ok()) {
            enter_state(STATE_READY);
        } else if (!safety_manager_safety_ok()) {
            enter_state(STATE_FAULT);
            g_fault_code = FAULT_SAFETY_OPEN;
        }
        break;

    case STATE_READY:
        break;

    case STATE_PRESS_RAMP:
        if (!safety_manager_pressure_interlocks_ok()) {
            set_fault(FAULT_SAFETY_OPEN);
            return;
        }
        {
            float forces[NUM_CHANNELS];
            float imb;
            force_control_get_status(forces, &imb);
            for (int i = 0; i < NUM_CHANNELS; i++) {
                if (forces[i] > FORCE_ABS_MAX_N) { set_fault(FAULT_OVER_FORCE); return; }
            }
            if (imb > FORCE_IMBALANCE_FAULT_N) { set_fault(FAULT_IMBALANCE); return; }
            if (force_control_is_holding()) enter_state(STATE_PRESS_HOLD);
        }
        break;

    case STATE_PRESS_HOLD:
        if (!safety_manager_pressure_interlocks_ok()) {
            set_fault(FAULT_SAFETY_OPEN);
            return;
        }
        {
            float forces[NUM_CHANNELS];
            float imb;
            force_control_get_status(forces, &imb);
            if (imb > FORCE_IMBALANCE_FAULT_N) { set_fault(FAULT_IMBALANCE); return; }
        }
        break;

    case STATE_RELEASE:
        {
            float forces[NUM_CHANNELS];
            force_control_get_status(forces, NULL);
            bool all_released = true;
            for (int i = 0; i < NUM_CHANNELS; i++) {
                if (forces[i] > FORCE_RELEASE_N) { all_released = false; break; }
            }
            if (all_released) {
                for (int i = 0; i < NUM_CHANNELS; i++) output_manager_set(OUT_DUMP_FL + i, false);
                enter_state(STATE_READY);
            }
        }
        break;

    default:
        break;
    }
}

SystemState state_machine_get_state(void) { return g_state; }
const char *state_machine_get_state_name(void) { return s_state_names[g_state]; }
FaultCode state_machine_get_fault(void) { return g_fault_code; }

void state_machine_button_press(void)
{
    switch (g_state) {
    case STATE_READY:
        if (safety_manager_pressure_interlocks_ok() && force_measure_is_calibrated()) {
            enter_state(STATE_PRESS_RAMP);
        }
        break;
    case STATE_PRESS_RAMP:
    case STATE_PRESS_HOLD:
        enter_state(STATE_RELEASE);
        break;
    case STATE_RELEASE:
        break;
    default:
        break;
    }
}

void state_machine_button_wash(void)
{
    if (g_state == STATE_READY && safety_manager_wash_interlocks_ok()) {
        clean_sequence_start();
    } else if (g_state >= STATE_WASH_MOVE && g_state <= STATE_WASH_RETURN) {
        clean_sequence_stop();
    }
}

void state_machine_button_press_long(void)
{
    if (g_state == STATE_FAULT && safety_manager_safety_ok()) {
        g_fault_code = FAULT_NONE;
        enter_state(STATE_INIT);
    }
}

void state_machine_encoder_delta(int8_t delta)
{
    g_target_force_x10 += (int32_t)delta;
    if (g_target_force_x10 < 100) g_target_force_x10 = 100;
    if (g_target_force_x10 > 1200) g_target_force_x10 = 1200;
}

int32_t state_machine_get_target_force_x10(void) { return g_target_force_x10; }
float state_machine_get_ramp_progress(void)
{
    if (g_state != STATE_PRESS_RAMP) return 0.0f;
    float forces[NUM_CHANNELS];
    force_control_get_status(forces, NULL);
    float target = g_target_force_x10 / 10.0f;
    float avg = 0;
    for (int i = 0; i < NUM_CHANNELS; i++) avg += forces[i];
    avg /= NUM_CHANNELS;
    return (avg / target) * 100.0f;
}
