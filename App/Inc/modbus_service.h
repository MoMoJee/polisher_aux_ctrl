#ifndef MODBUS_SERVICE_H
#define MODBUS_SERVICE_H

#include "app_common.h"

void modbus_service_init(void);
void modbus_service_process(void);
bool modbus_service_has_command(void);
uint8_t modbus_service_get_command(void);
float modbus_service_get_target_force(void);
void modbus_service_clear_command(void);
void modbus_service_set_state(SystemState state, FaultCode fault, uint16_t interlocks);
void modbus_service_set_forces(const float forces[NUM_CHANNELS]);
void modbus_service_set_valve_commands(const float commands[NUM_CHANNELS]);
void modbus_service_set_imbalance(float imbalance);
void modbus_service_set_firmware_version(uint8_t major, uint8_t minor);
void modbus_service_set_config_version(uint16_t version, bool crc_valid);
void modbus_service_rx_callback(uint8_t byte);
void modbus_service_frame_complete_callback(uint16_t len);
uint8_t *modbus_service_get_rx_buffer(void);
uint16_t modbus_service_get_rx_buffer_size(void);

#endif
