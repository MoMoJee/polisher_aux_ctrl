#ifndef APP_COMMON_H
#define APP_COMMON_H

#include <stdint.h>
#include <stdbool.h>

#define NUM_CHANNELS 4
#define CH_FL  0
#define CH_FR  1
#define CH_RR  2
#define CH_RL  3

#define FORCE_MIN_N      10.0f
#define FORCE_MAX_N      120.0f
#define FORCE_ABS_MAX_N  150.0f
#define FORCE_RELEASE_N  5.0f
#define FORCE_IMBALANCE_WARN_N  10.0f
#define FORCE_IMBALANCE_FAULT_N 15.0f
#define PRESS_RAMP_RATE_N_S     10.0f
#define VALVE_MAX_MPA   0.35f
#define VALVE_RATED_MPA 0.6f
#define CYLINDER_DIAMETER_MM 20.0f
#define CYLINDER_EFFICIENCY   0.90f

#define ADC_TIMEOUT_MS    25
#define ADC_MAX_CONSECUTIVE_TIMEOUTS 3
#define ADC_DISCARD_SAMPLES 10

#define DEBOUNCE_MS_INPUT    50
#define DEBOUNCE_MS_BUTTON   30
#define LONG_PRESS_MS        2000

#define WASH_WET_SECONDS   8
#define WASH_AIR_SECONDS   6
#define WASH_ARM_TIMEOUT_SEC  3
#define RELEASE_TIMEOUT_SEC   3

#define MODBUS_ADDRESS   1
#define MODBUS_BAUDRATE  115200
#define MODBUS_RX_BUF_SIZE 256
#define MODBUS_FRAME_TIMEOUT_MS 2
#define MODBUS_CONN_TIMEOUT_MS  2000

#define OLED_ADDR_7BIT   0x3C
#define MCP4728_ADDR_7BIT 0x60
#define OLED_REFRESH_MS  100
#define OLED_LINE_HEIGHT 8

#define FAULT_LOG_SIZE   16
#define CONFIG_MAGIC      0x4D4F5043
#define CONFIG_FLASH_SIZE 2048

#define PI_DT_DEFAULT     0.0125f
#define FILTER_TAU_MS     30.0f

typedef enum {
    STATE_INIT = 0,
    STATE_READY,
    STATE_PRESS_RAMP,
    STATE_PRESS_HOLD,
    STATE_RELEASE,
    STATE_WASH_MOVE,
    STATE_WASH_WET,
    STATE_WASH_AIR,
    STATE_WASH_RETURN,
    STATE_FAULT
} SystemState;

typedef enum {
    FAULT_NONE               = 0,
    FAULT_SAFETY_OPEN        = 1,
    FAULT_HSE_FAIL           = 2,
    FAULT_ADC_TIMEOUT_FL     = 10,
    FAULT_ADC_TIMEOUT_FR     = 11,
    FAULT_ADC_TIMEOUT_RR     = 12,
    FAULT_ADC_TIMEOUT_RL     = 13,
    FAULT_LOADCELL_RANGE_FL  = 20,
    FAULT_LOADCELL_RANGE_FR  = 21,
    FAULT_LOADCELL_RANGE_RR  = 22,
    FAULT_LOADCELL_RANGE_RL  = 23,
    FAULT_OVER_FORCE         = 30,
    FAULT_IMBALANCE          = 31,
    FAULT_RELEASE_TIMEOUT    = 32,
    FAULT_ARM_MOVE_TIMEOUT   = 40,
    FAULT_ARM_CONFLICT       = 41,
    FAULT_WATER_LOW          = 42,
    FAULT_AIR_LOST           = 43,
    FAULT_I2C_FAIL           = 50,
    FAULT_DAC_FAIL           = 51,
    FAULT_CONFIG_CRC         = 60,
    FAULT_WATCHDOG_RESET     = 70
} FaultCode;

typedef struct {
    int32_t raw;
    int32_t filtered_raw;
    float   force_n;
    bool    valid;
    uint32_t last_timestamp_ms;
    uint32_t error_count;
    uint32_t timeout_count;
} ChannelData;

typedef struct {
    float kp;
    float ki;
    float integral;
    float integral_max;
    float output;
    bool  saturated;
} PiController;

typedef struct {
    float setpoint_n[NUM_CHANNELS];
    float force_n[NUM_CHANNELS];
    float valve_command_mpa[NUM_CHANNELS];
    float feedforward_mpa[NUM_CHANNELS];
    PiController pi[NUM_CHANNELS];
    float imbalance;
    float ramp_current_n;
    uint32_t ramp_start_ms;
    bool    active;
} PressureControl;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t length;
    uint32_t sequence;
    uint32_t crc;
    float cal_zero[NUM_CHANNELS];
    float cal_scale[NUM_CHANNELS];
    bool  channel_enabled[NUM_CHANNELS];
    float cal_points_raw[4][NUM_CHANNELS];
    float cal_points_n[4][NUM_CHANNELS];
    float kp[NUM_CHANNELS];
    float ki[NUM_CHANNELS];
    float integral_max;
    float ramp_rate_n_s;
    float force_limit_n;
    float valve_limit_mpa;
    float cylinder_diameter_mm;
    float cylinder_efficiency;
    float valve_rated_mpa;
    float dac_gain;
    uint8_t wash_wet_s;
    uint8_t wash_air_s;
    uint8_t arm_timeout_s;
    uint8_t release_timeout_s;
    uint8_t modbus_addr;
    uint32_t modbus_baudrate;
} ConfigData;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t length;
    uint32_t sequence;
    uint32_t crc;
    ConfigData config;
    uint8_t padding[CONFIG_FLASH_SIZE - sizeof(uint32_t)*5 - sizeof(ConfigData)];
} ConfigBlock;

typedef struct {
    uint32_t timestamp_s;
    FaultCode code;
    SystemState state;
    float force_snapshot[NUM_CHANNELS];
} FaultRecord;

typedef struct {
    ConfigBlock block_a;
    ConfigBlock block_b;
    FaultRecord faults[FAULT_LOG_SIZE];
    uint8_t fault_write_idx;
    uint32_t fault_crc;
} PersistentData;

#define CONFIG_FLASH_PAGE_SIZE 2048

#endif
