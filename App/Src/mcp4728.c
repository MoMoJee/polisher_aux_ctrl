#include "mcp4728.h"
#include "main.h"
#include <string.h>

extern void MX_I2C1_Init(void);

static bool g_online;
static uint32_t g_error_count;
static uint16_t g_last_values[NUM_CHANNELS];

#define I2C_TIMEOUT 5
#define MCP4728_I2C_HANDLE hi2c1

void mcp4728_init(void)
{
    g_online = false;
    g_error_count = 0;
    memset(g_last_values, 0, sizeof(g_last_values));
    mcp4728_set_all_zero();
}

static bool i2c_write(uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&MCP4728_I2C_HANDLE,
        MCP4728_ADDR_7BIT << 1, data, len, I2C_TIMEOUT);
    return status == HAL_OK;
}

static bool write_dac_channel(uint8_t ch, uint16_t value)
{
    uint8_t data[8];
    data[0] = 0x40 | ((ch & 0x03) << 1);
    data[1] = (value >> 8) & 0x0F;
    data[2] = value & 0xFF;
    return i2c_write(data, 3);
}

static bool write_sequential(uint16_t values[4])
{
    uint8_t data[8];
    data[0] = 0x40;
    for (int i = 0; i < 4; i++) {
        data[1 + i*2] = (values[i] >> 8) & 0x0F;
        data[2 + i*2] = values[i] & 0xFF;
    }
    return i2c_write(data, 9);
}

bool mcp4728_write_channel(uint8_t ch, uint16_t value)
{
    if (ch >= 4) return false;
    if (!write_dac_channel(ch, value)) {
        g_error_count++;
        g_online = false;
        return false;
    }
    g_last_values[ch] = value;
    g_online = true;
    return true;
}

bool mcp4728_write_all_channels(const uint16_t values[4])
{
    if (!write_sequential((uint16_t *)values)) {
        g_error_count++;
        g_online = false;
        return false;
    }
    memcpy(g_last_values, values, sizeof(g_last_values));
    g_online = true;
    return true;
}

bool mcp4728_set_all_zero(void)
{
    uint16_t zeros[4] = {0, 0, 0, 0};
    bool ok = mcp4728_write_all_channels(zeros);
    if (!ok) {
        mcp4728_i2c_recovery();
        ok = mcp4728_write_all_channels(zeros);
    }
    return ok;
}

bool mcp4728_is_online(void) { return g_online; }
uint32_t mcp4728_get_error_count(void) { return g_error_count; }

void mcp4728_i2c_recovery(void)
{
    HAL_I2C_DeInit(&MCP4728_I2C_HANDLE);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 5; d++);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        for (volatile int d = 0; d < 5; d++);
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);
    MX_I2C1_Init();
}
