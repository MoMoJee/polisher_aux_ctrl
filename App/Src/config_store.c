#include "config_store.h"
#include "main.h"
#include <string.h>

static ConfigData g_config;
static bool g_config_valid;

static uint32_t flash_page_addr(void)
{
    return (uint32_t)(FLASH_BASE + 128 * 1024 - CONFIG_FLASH_SIZE);
}

static uint32_t calc_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFF;
    extern CRC_HandleTypeDef hcrc;
    hcrc.Instance->CR |= CRC_CR_RESET;
    uint32_t words = len / 4;
    uint32_t remainder = len % 4;
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w;
        memcpy(&w, data + i * 4, 4);
        hcrc.Instance->DR = w;
    }
    if (remainder) {
        uint32_t w = 0;
        memcpy(&w, data + words * 4, remainder);
        hcrc.Instance->DR = w;
    }
    crc = hcrc.Instance->DR;
    return crc;
}

uint32_t config_store_calculate_crc(const ConfigData *config)
{
    return calc_crc32((const uint8_t *)config, sizeof(ConfigData));
}

void config_store_init(void)
{
    PersistentData *pd = (PersistentData *)flash_page_addr();
    bool a_valid = (pd->block_a.magic == CONFIG_MAGIC) &&
                   (calc_crc32((const uint8_t *)&pd->block_a.config, sizeof(ConfigData)) == pd->block_a.crc);
    bool b_valid = (pd->block_b.magic == CONFIG_MAGIC) &&
                   (calc_crc32((const uint8_t *)&pd->block_b.config, sizeof(ConfigData)) == pd->block_b.crc);

    if (a_valid && b_valid) {
        const ConfigBlock *cb = (pd->block_a.sequence >= pd->block_b.sequence) ? &pd->block_a : &pd->block_b;
        memcpy(&g_config, &cb->config, sizeof(ConfigData));
        g_config_valid = true;
    } else if (a_valid) {
        memcpy(&g_config, &pd->block_a.config, sizeof(ConfigData));
        g_config_valid = true;
    } else if (b_valid) {
        memcpy(&g_config, &pd->block_b.config, sizeof(ConfigData));
        g_config_valid = true;
    } else {
        config_store_load_defaults(&g_config);
        g_config_valid = false;
    }
}

bool config_store_is_valid(void) { return g_config_valid; }

bool config_store_load(ConfigData *config)
{
    if (!g_config_valid) return false;
    memcpy(config, &g_config, sizeof(ConfigData));
    return true;
}

static uint32_t get_page(uint32_t addr) { return addr / FLASH_PAGE_SIZE; }

bool config_store_save(const ConfigData *config)
{
    uint32_t base = flash_page_addr();
    uint32_t page_start = get_page(base);

    PersistentData *pd = (PersistentData *)base;
    bool write_a = (pd->block_a.sequence <= pd->block_b.sequence);

    __disable_irq();
    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Page = page_start;
    erase.NbPages = 1;

    uint32_t err;
    HAL_FLASHEx_Erase(&erase, &err);

    ConfigBlock *target = write_a ? &pd->block_a : &pd->block_b;
    uint32_t new_seq = (write_a ? pd->block_b.sequence : pd->block_a.sequence) + 1;

    uint64_t *src64 = (uint64_t *)config;
    uint64_t *dst64 = (uint64_t *)target;
    uint32_t count = sizeof(ConfigData) / 8;

    for (uint32_t i = 0; i < count; i++) {
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)(dst64 + i), src64[i]);
    }

    uint32_t header_data[4];
    uint32_t crc_val = calc_crc32((const uint8_t *)config, sizeof(ConfigData));
    header_data[0] = CONFIG_MAGIC;
    header_data[1] = 0;
    header_data[2] = new_seq;
    header_data[3] = crc_val;
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)target, *(uint64_t *)&header_data[0]);
    HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)((uint32_t *)target + 2), *(uint64_t *)&header_data[2]);

    HAL_FLASH_Lock();
    __enable_irq();

    memcpy(&g_config, config, sizeof(ConfigData));
    g_config_valid = true;
    return true;
}

bool config_store_is_writing(void) { return false; }

void config_store_load_defaults(ConfigData *config)
{
    memset(config, 0, sizeof(ConfigData));
    for (int i = 0; i < NUM_CHANNELS; i++) {
        config->cal_zero[i] = 0.0f;
        config->cal_scale[i] = 1.0f;
        config->channel_enabled[i] = true;
        config->kp[i] = 0.15f;
        config->ki[i] = 0.02f;
    }
    config->integral_max = 0.08f;
    config->ramp_rate_n_s = PRESS_RAMP_RATE_N_S;
    config->force_limit_n = FORCE_ABS_MAX_N;
    config->valve_limit_mpa = VALVE_MAX_MPA;
    config->cylinder_diameter_mm = CYLINDER_DIAMETER_MM;
    config->cylinder_efficiency = CYLINDER_EFFICIENCY;
    config->valve_rated_mpa = VALVE_RATED_MPA;
    config->dac_gain = 2.0f;
    config->wash_wet_s = WASH_WET_SECONDS;
    config->wash_air_s = WASH_AIR_SECONDS;
    config->arm_timeout_s = WASH_ARM_TIMEOUT_SEC;
    config->release_timeout_s = RELEASE_TIMEOUT_SEC;
    config->modbus_addr = MODBUS_ADDRESS;
    config->modbus_baudrate = MODBUS_BAUDRATE;
}
