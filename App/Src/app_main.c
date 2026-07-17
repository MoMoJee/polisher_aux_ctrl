#include "app_main.h"
#include "safety_manager.h"
#include "state_machine.h"
#include "ads1232_quad.h"
#include "force_measure.h"
#include "force_control.h"
#include "mcp4728.h"
#include "output_manager.h"
#include "clean_sequence.h"
#include "panel_ui.h"
#include "modbus_service.h"
#include "config_store.h"
#include "fault_log.h"
#include "main.h"

static volatile uint32_t g_uptime_ms;
static volatile uint32_t g_10ms_tick_count;
static volatile bool g_10ms_flag;
static volatile bool g_100ms_flag;
static volatile bool g_100ms_oled_flag;
static bool g_healthy;
static uint32_t g_health_counter;

static uint8_t g_button_press_state;
static uint8_t g_button_wash_state;
static int8_t g_encoder_delta;
static uint32_t g_button_press_last_ms;
static uint32_t g_button_wash_last_ms;
static uint8_t g_encoder_last;

void app_main_10ms_tick(void)
{
    g_10ms_flag = true;
    g_uptime_ms += 10;
    g_10ms_tick_count++;
    static uint8_t cnt100;
    if (++cnt100 >= 10) { cnt100 = 0; g_100ms_flag = true; }
    static uint8_t cnt_oled;
    if (++cnt_oled >= 10) { cnt_oled = 0; g_100ms_oled_flag = true; }
}

void app_main_init(void)
{
    g_uptime_ms = 0;
    g_10ms_tick_count = 0;
    g_10ms_flag = false;
    g_100ms_flag = false;
    g_100ms_oled_flag = false;
    g_healthy = true;
    g_health_counter = 0;
    g_button_press_state = 0;
    g_button_wash_state = 0;
    g_encoder_delta = 0;
    g_encoder_last = 0;
    g_button_press_last_ms = 0;
    g_button_wash_last_ms = 0;

    output_manager_init();
    config_store_init();
    fault_log_init();

    ConfigData config;
    if (config_store_load(&config)) {
        force_measure_load_config(&config);
        force_control_load_config(&config);
    }

    safety_manager_init();
    ads1232_quad_init();
    force_measure_init();
    force_control_init();
    mcp4728_init();
    state_machine_init();
    clean_sequence_init();
    panel_ui_init();
    modbus_service_init();

    panel_ui_show_message("Polisher Aux Ctrl", "INIT...");
    HAL_Delay(1000);
}

static void poll_buttons(void)
{
    bool press_now = !HAL_GPIO_ReadPin(DI_KEY_PRESS_N_GPIO_Port, DI_KEY_PRESS_N_Pin);
    bool wash_now = !HAL_GPIO_ReadPin(DI_KEY_WASH_N_GPIO_Port, DI_KEY_WASH_N_Pin);

    if (press_now) {
        if (g_button_press_state < 255) g_button_press_state++;
    } else {
        if (g_button_press_state > 0) {
            if (g_button_press_state >= 3) {
                uint32_t held = HAL_GetTick() - g_button_press_last_ms;
                if (held >= LONG_PRESS_MS) state_machine_button_press_long();
                else state_machine_button_press();
            }
            g_button_press_state = 0;
        }
    }
    if (press_now && g_button_press_state == 1) g_button_press_last_ms = HAL_GetTick();

    if (wash_now) {
        if (g_button_wash_state < 255) g_button_wash_state++;
    } else {
        if (g_button_wash_state > 0) {
            if (g_button_wash_state >= 3) state_machine_button_wash();
            g_button_wash_state = 0;
        }
    }
}

static void poll_encoder(void)
{
    uint8_t a = HAL_GPIO_ReadPin(ENC_PRESS_A_GPIO_Port, ENC_PRESS_A_Pin) ? 1 : 0;
    uint8_t b = HAL_GPIO_ReadPin(ENC_PRESS_B_GPIO_Port, ENC_PRESS_B_Pin) ? 1 : 0;
    uint8_t state = (a << 1) | b;
    static const int8_t table[4][4] = {
        {0, 1,-1, 0},
        {-1,0, 0, 1},
        {1, 0, 0,-1},
        {0,-1, 1, 0}
    };
    int8_t delta = table[g_encoder_last][state];
    g_encoder_last = state;
    if (delta) state_machine_encoder_delta(delta);
}

void app_main_run(void)
{
    while (1) {
        if (!g_10ms_flag) continue;
        g_10ms_flag = false;

        safety_manager_10ms_task();
        ads1232_quad_10ms_task();
        output_manager_10ms_task();
        state_machine_10ms_task();
        clean_sequence_10ms_task();

        if (ads1232_quad_all_ready()) {
            ads1232_quad_read_all();
            force_measure_update();
            force_control_update();

            SystemState st = state_machine_get_state();
            if (st == STATE_PRESS_RAMP || st == STATE_PRESS_HOLD) {
                float forces[NUM_CHANNELS], imb;
                force_control_get_status(forces, &imb);
                modbus_service_set_forces(forces);
                modbus_service_set_imbalance(imb);
                float cmds[NUM_CHANNELS];
                force_control_get_valve_commands(cmds);
                modbus_service_set_valve_commands(cmds);
            }
            modbus_service_set_state(st, state_machine_get_fault(),
                                     safety_manager_get_interlock_bits());

            if (modbus_service_has_command()) {
                uint8_t cmd = modbus_service_get_command();
                if (cmd & 0x01) state_machine_button_press();
                if (cmd & 0x02) state_machine_button_press();
                if (cmd & 0x04) state_machine_button_wash();
                if (cmd & 0x08) clean_sequence_stop();
                if (cmd & 0x10) state_machine_button_press_long();
            }
        }

        modbus_service_process();

        poll_buttons();
        poll_encoder();

        if (g_100ms_oled_flag) {
            g_100ms_oled_flag = false;
            SystemState st = state_machine_get_state();
            panel_ui_set_state(st);
            panel_ui_set_target(state_machine_get_target_force_x10() / 10.0f);

            CleanPhase cp = clean_sequence_get_phase();
            if (cp != CLEAN_IDLE && cp != CLEAN_DONE) {
                panel_ui_set_wash_phase(clean_sequence_get_phase_name(),
                    clean_sequence_get_remaining_ms() / 1000);
            } else {
                float forces[NUM_CHANNELS], imb;
                force_control_get_status(forces, &imb);
                panel_ui_set_forces(forces, imb);
                if (st == STATE_FAULT) {
                    panel_ui_set_fault(state_machine_get_fault(), "CHECK SAFETY");
                }
            }
            panel_ui_100ms_task();
        }

        if (g_100ms_flag) {
            g_100ms_flag = false;
            if (g_health_counter++ > 1000) g_healthy = true;
        }
    }
}

void app_main_feed_watchdog(void)
{
    if (g_healthy) {
        HAL_IWDG_Refresh(&hiwdg);
    }
}

bool app_main_is_healthy(void) { return g_healthy; }
uint32_t app_main_get_uptime_ms(void) { return g_uptime_ms; }
uint32_t app_main_get_uptime_s(void) { return g_uptime_ms / 1000; }
