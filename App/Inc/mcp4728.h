#ifndef MCP4728_H
#define MCP4728_H

#include "app_common.h"

void mcp4728_init(void);
bool mcp4728_write_all_channels(const uint16_t values[4]);
bool mcp4728_write_channel(uint8_t ch, uint16_t value);
bool mcp4728_set_all_zero(void);
bool mcp4728_is_online(void);
uint32_t mcp4728_get_error_count(void);
void mcp4728_i2c_recovery(void);

#endif
