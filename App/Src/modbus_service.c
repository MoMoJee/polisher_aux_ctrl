#include "modbus_service.h"
#include "main.h"
#include <string.h>

#define MODBUS_TIMEOUT_MS 3

static uint8_t g_rx_buf[MODBUS_RX_BUF_SIZE];
static volatile uint16_t g_rx_len;
static volatile bool g_frame_ready;

static uint8_t g_state;
static uint8_t g_fault_code;
static uint16_t g_interlocks;
static int16_t g_forces_x10[NUM_CHANNELS];
static int16_t g_valve_kpa[NUM_CHANNELS];
static int16_t g_imbalance_x10;
static int16_t g_target_force_x10;
static uint8_t g_command;
static bool g_command_pending;
static uint8_t g_fw_version_major;
static uint8_t g_fw_version_minor;
static uint16_t g_config_version_crc;

static uint16_t calc_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else         crc >>= 1;
        }
    }
    return crc;
}

void modbus_service_init(void)
{
    memset(g_rx_buf, 0, sizeof(g_rx_buf));
    g_rx_len = 0;
    g_frame_ready = false;
    g_state = 0;
    g_fault_code = 0;
    g_interlocks = 0;
    memset(g_forces_x10, 0, sizeof(g_forces_x10));
    memset(g_valve_kpa, 0, sizeof(g_valve_kpa));
    g_imbalance_x10 = 0;
    g_target_force_x10 = 500;
    g_command = 0;
    g_command_pending = false;
    g_fw_version_major = 1;
    g_fw_version_minor = 0;
    g_config_version_crc = 0x8000;
}

void modbus_service_process(void)
{
    if (!g_frame_ready) return;
    g_frame_ready = false;

    if (g_rx_len < 8) return;
    if (g_rx_buf[0] != MODBUS_ADDRESS) return;

    uint16_t crc_recv = g_rx_buf[g_rx_len - 1] | ((uint16_t)g_rx_buf[g_rx_len - 2] << 8);
    uint16_t crc_calc = calc_crc16(g_rx_buf, g_rx_len - 2);
    if (crc_recv != crc_calc) return;

    uint8_t func = g_rx_buf[1];
    uint8_t tx_buf[MODBUS_RX_BUF_SIZE];
    uint16_t tx_len;

    switch (func) {
    case 0x03: {
        uint16_t start = (g_rx_buf[2] << 8) | g_rx_buf[3];
        uint16_t count = (g_rx_buf[4] << 8) | g_rx_buf[5];
        if (count > 32) count = 32;
        tx_buf[0] = MODBUS_ADDRESS;
        tx_buf[1] = 0x03;
        tx_buf[2] = count * 2;
        for (uint16_t i = 0; i < count; i++) {
            uint16_t val = 0;
            uint16_t addr = start + i;
            switch (addr) {
            case 0x0000: val = g_state; break;
            case 0x0001: val = g_fault_code; break;
            case 0x0002: val = g_interlocks; break;
            case 0x0010: val = (uint16_t)g_target_force_x10; break;
            case 0x0020: val = (uint16_t)g_forces_x10[0]; break;
            case 0x0021: val = (uint16_t)g_forces_x10[1]; break;
            case 0x0022: val = (uint16_t)g_forces_x10[2]; break;
            case 0x0023: val = (uint16_t)g_forces_x10[3]; break;
            case 0x0030: val = (uint16_t)g_valve_kpa[0]; break;
            case 0x0031: val = (uint16_t)g_valve_kpa[1]; break;
            case 0x0032: val = (uint16_t)g_valve_kpa[2]; break;
            case 0x0033: val = (uint16_t)g_valve_kpa[3]; break;
            case 0x0040: val = (uint16_t)g_imbalance_x10; break;
            case 0x0050: val = (g_fw_version_major << 8) | g_fw_version_minor; break;
            case 0x0051: val = g_config_version_crc; break;
            default: break;
            }
            tx_buf[3 + i*2] = val >> 8;
            tx_buf[4 + i*2] = val & 0xFF;
        }
        tx_len = 3 + count * 2;
        break;
    }
    case 0x06: {
        uint16_t addr = (g_rx_buf[2] << 8) | g_rx_buf[3];
        uint16_t val = (g_rx_buf[4] << 8) | g_rx_buf[5];
        bool ok = false;
        switch (addr) {
        case 0x0010:
            if (val >= 100 && val <= 1200) {
                g_target_force_x10 = (int16_t)val;
                ok = true;
            }
            break;
        case 0x0011:
            g_command = val & 0xFF;
            g_command_pending = true;
            ok = true;
            break;
        }
        if (ok) memcpy(tx_buf, g_rx_buf, 6);
        else {
            tx_buf[0] = MODBUS_ADDRESS;
            tx_buf[1] = 0x86;
            tx_buf[2] = 0x03;
            tx_len = 3;
            goto send_crc;
        }
        tx_len = 6;
        break;
    }
    default:
        tx_buf[0] = MODBUS_ADDRESS;
        tx_buf[1] = func | 0x80;
        tx_buf[2] = 0x01;
        tx_len = 3;
        goto send_crc;
    }

send_crc:
    {
        uint16_t crc = calc_crc16(tx_buf, tx_len);
        tx_buf[tx_len] = crc & 0xFF;
        tx_buf[tx_len+1] = crc >> 8;
        HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);
        HAL_UART_Transmit(&huart1, tx_buf, tx_len + 2, 50);
        HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
    }
}

bool modbus_service_has_command(void) { return g_command_pending; }

uint8_t modbus_service_get_command(void)
{
    g_command_pending = false;
    return g_command;
}

float modbus_service_get_target_force(void) { return g_target_force_x10 / 10.0f; }

void modbus_service_clear_command(void) { g_command_pending = false; }

void modbus_service_set_state(SystemState state, FaultCode fault, uint16_t interlocks)
{
    g_state = state;
    g_fault_code = fault;
    g_interlocks = interlocks;
}

void modbus_service_set_forces(const float forces[NUM_CHANNELS])
{
    for (int i = 0; i < NUM_CHANNELS; i++) g_forces_x10[i] = (int16_t)(forces[i] * 10.0f);
}

void modbus_service_set_valve_commands(const float commands[NUM_CHANNELS])
{
    for (int i = 0; i < NUM_CHANNELS; i++) g_valve_kpa[i] = (int16_t)(commands[i] * 1000.0f);
}

void modbus_service_set_imbalance(float imbalance) { g_imbalance_x10 = (int16_t)(imbalance * 10.0f); }

void modbus_service_set_firmware_version(uint8_t major, uint8_t minor) { g_fw_version_major = major; g_fw_version_minor = minor; }

void modbus_service_set_config_version(uint16_t version, bool crc_valid) { g_config_version_crc = version | (crc_valid ? 0x8000 : 0); }

void modbus_service_rx_callback(uint8_t byte) { (void)byte; }

void modbus_service_frame_complete_callback(uint16_t len)
{
    if (len > 0 && len <= MODBUS_RX_BUF_SIZE) {
        g_rx_len = len;
        g_frame_ready = true;
    }
}

uint8_t *modbus_service_get_rx_buffer(void) { return g_rx_buf; }
uint16_t modbus_service_get_rx_buffer_size(void) { return MODBUS_RX_BUF_SIZE; }
